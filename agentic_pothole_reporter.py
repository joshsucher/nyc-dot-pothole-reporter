import os
import re
import ast
import sys
import json
import time
import hashlib
import logging
from threading import Thread
from datetime import datetime, timezone
from typing import Any, Dict, Optional, Tuple

import psycopg
import requests
from pydantic import BaseModel
from anchorbrowser import Anchorbrowser
from flask import Flask, jsonify, request
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb
from replit.object_storage import Client

app = Flask(__name__)

# -----------------------------------------------------------------------------
# Logging
# -----------------------------------------------------------------------------
LOG_LEVEL = os.environ.get("LOG_LEVEL", "INFO").upper()

logging.basicConfig(
    level=getattr(logging, LOG_LEVEL, logging.INFO),
    format="%(asctime)s %(levelname)s %(name)s %(message)s",
    stream=sys.stdout,
)

logger = logging.getLogger("ttn_pothole")
logging.getLogger("werkzeug").setLevel(logging.WARNING)


def log_event(level: int, message: str, event_id: Optional[str] = None, **fields):
    extras = []
    if event_id:
        extras.append(f"event_id={event_id}")
    for k, v in fields.items():
        extras.append(f"{k}={v!r}")
    suffix = " " + " ".join(extras) if extras else ""
    logger.log(level, f"{message}{suffix}")


# -----------------------------------------------------------------------------
# Config
# -----------------------------------------------------------------------------
ANCHORBROWSER_API_KEY = os.environ.get("ANCHORBROWSER_API_KEY", "").strip()
TTN_WEBHOOK_TOKEN = os.environ.get("TTN_WEBHOOK_TOKEN", "").strip()
CONTACT_FIRST_NAME = os.environ.get("CONTACT_FIRST_NAME", "").strip()
CONTACT_LAST_NAME = os.environ.get("CONTACT_LAST_NAME", "").strip()
CONTACT_EMAIL = os.environ.get("CONTACT_EMAIL", "").strip()
NTFY_URL = os.environ.get("NTFY_URL", "https://ntfy.sh").rstrip("/")
NTFY_TOPIC = os.environ.get("NTFY_TOPIC", "NYCPotholeReporter").strip() or "NYCPotholeReporter"
NTFY_API_KEY = os.environ.get("NTFY_ACCESS_TOKEN", "").strip()

NOMINATIM_URL = "https://nominatim.openstreetmap.org/reverse"

BOROUGH_MAP = {
    "Manhattan": "Manhattan",
    "New York": "Manhattan",
    "Brooklyn": "Brooklyn",
    "Queens": "Queens",
    "Bronx": "The Bronx",
    "The Bronx": "The Bronx",
    "Staten Island": "Staten Island",
}

HIGHWAY_PATTERNS = re.compile(
    r"\b(expressway|expy|highway|hwy|parkway|pkwy|turnpike|tpke|"
    r"interstate|i-\d|thruway|bridge|tunnel)\b",
    re.IGNORECASE,
)


class DefectResult(BaseModel):
    defect_id: str
    summary: Optional[str] = None


TERMINAL_STATUSES = {
    "no_gps_fix",
    "invalid_ttn_payload",
    "not_valid_nyc_street_address",
    "submitted",
    "anchor_result_unparsed",
    "anchor_task_failed",
    "reverse_geocode_failed",
    "task_failed",
}

IN_PROGRESS_STATUSES = {
    "queued",
    "processing",
    "received",
}


# -----------------------------------------------------------------------------
# Database
# -----------------------------------------------------------------------------
def get_db_conn():
    database_url = os.environ.get("DATABASE_URL")
    if database_url:
        return psycopg.connect(database_url, row_factory=dict_row)

    return psycopg.connect(
        host=os.environ["PGHOST"],
        user=os.environ["PGUSER"],
        password=os.environ["PGPASSWORD"],
        dbname=os.environ["PGDATABASE"],
        port=os.environ.get("PGPORT", 5432),
        row_factory=dict_row,
    )


def init_db():
    with get_db_conn() as conn:
        with conn.cursor() as cur:
            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS pothole_events (
                    event_id TEXT PRIMARY KEY,
                    ttn_device_id TEXT,
                    ttn_application_id TEXT,
                    status TEXT NOT NULL,
                    lat DOUBLE PRECISION,
                    lon DOUBLE PRECISION,
                    hdop DOUBLE PRECISION,
                    gps_fix BOOLEAN,
                    date_observed TIMESTAMPTZ,
                    defect_id TEXT,
                    defect_summary TEXT,
                    task_prompt TEXT,
                    screenshot_object_name TEXT,
                    error TEXT,
                    received_payload JSONB,
                    decoded_payload JSONB,
                    geocode JSONB,
                    resolved_address JSONB,
                    anchor JSONB,
                    created_at TIMESTAMPTZ NOT NULL DEFAULT NOW(),
                    updated_at TIMESTAMPTZ NOT NULL DEFAULT NOW()
                );
                """
            )
            cur.execute(
                """
                CREATE INDEX IF NOT EXISTS idx_pothole_events_created_at
                ON pothole_events (created_at DESC);
                """
            )

            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS task_prompt TEXT;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS screenshot_object_name TEXT;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS error TEXT;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS received_payload JSONB;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS decoded_payload JSONB;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS geocode JSONB;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS resolved_address JSONB;")
            cur.execute("ALTER TABLE pothole_events ADD COLUMN IF NOT EXISTS anchor JSONB;")
            cur.execute("ALTER TABLE pothole_events DROP COLUMN IF EXISTS screenshot_bucket_id;")
        conn.commit()


def get_event_by_id(event_id: str) -> Optional[Dict[str, Any]]:
    with get_db_conn() as conn:
        with conn.cursor() as cur:
            cur.execute(
                "SELECT * FROM pothole_events WHERE event_id = %s",
                (event_id,),
            )
            return cur.fetchone()


def compute_event_id(payload: Dict[str, Any]) -> str:
    end_device_ids = payload.get("end_device_ids", {}) or {}
    application_ids = end_device_ids.get("application_ids", {}) or {}
    uplink_message = payload.get("uplink_message", {}) or {}
    decoded_payload = uplink_message.get("decoded_payload", {}) or {}

    stable_parts = {
        "application_id": application_ids.get("application_id"),
        "device_id": end_device_ids.get("device_id"),
        "dev_eui": end_device_ids.get("dev_eui"),
        "f_port": uplink_message.get("f_port"),
        "f_cnt": uplink_message.get("f_cnt"),
        "frm_payload": uplink_message.get("frm_payload"),
        "unix_time": decoded_payload.get("unix_time"),
        "timestamp": decoded_payload.get("timestamp"),
        "latitude": decoded_payload.get("latitude"),
        "longitude": decoded_payload.get("longitude"),
        "gps_fix": decoded_payload.get("gps_fix"),
        "received_at": payload.get("received_at"),
    }

    stable_json = json.dumps(stable_parts, sort_keys=True, separators=(",", ":"))
    digest = hashlib.sha256(stable_json.encode("utf-8")).hexdigest()
    return f"ttn_{digest[:32]}"


def build_response_payload(event: Dict[str, Any], deduplicated: bool = False):
    return {
        "ok": True,
        "event_id": event["event_id"],
        "status": event.get("status"),
        "defect_id": event.get("defect_id"),
        "deduplicated": deduplicated,
    }


def jsonb_or_none(value: Any) -> Any:
    if value is None:
        return None
    return Jsonb(value)


def upsert_event(event: Dict[str, Any]) -> None:
    fields = [
        "event_id",
        "ttn_device_id",
        "ttn_application_id",
        "status",
        "lat",
        "lon",
        "hdop",
        "gps_fix",
        "date_observed",
        "defect_id",
        "defect_summary",
        "task_prompt",
        "screenshot_object_name",
        "error",
        "received_payload",
        "decoded_payload",
        "geocode",
        "resolved_address",
        "anchor",
    ]

    json_fields = {
        "received_payload",
        "decoded_payload",
        "geocode",
        "resolved_address",
        "anchor",
    }

    values = []
    for field in fields:
        value = event.get(field)
        if field in json_fields:
            values.append(jsonb_or_none(value))
        else:
            values.append(value)

    with get_db_conn() as conn:
        with conn.cursor() as cur:
            cur.execute(
                f"""
                INSERT INTO pothole_events ({", ".join(fields)})
                VALUES ({", ".join(["%s"] * len(fields))})
                ON CONFLICT (event_id)
                DO UPDATE SET
                    ttn_device_id = EXCLUDED.ttn_device_id,
                    ttn_application_id = EXCLUDED.ttn_application_id,
                    status = EXCLUDED.status,
                    lat = EXCLUDED.lat,
                    lon = EXCLUDED.lon,
                    hdop = EXCLUDED.hdop,
                    gps_fix = EXCLUDED.gps_fix,
                    date_observed = EXCLUDED.date_observed,
                    defect_id = EXCLUDED.defect_id,
                    defect_summary = EXCLUDED.defect_summary,
                    task_prompt = EXCLUDED.task_prompt,
                    screenshot_object_name = EXCLUDED.screenshot_object_name,
                    error = EXCLUDED.error,
                    received_payload = EXCLUDED.received_payload,
                    decoded_payload = EXCLUDED.decoded_payload,
                    geocode = EXCLUDED.geocode,
                    resolved_address = EXCLUDED.resolved_address,
                    anchor = EXCLUDED.anchor,
                    updated_at = NOW()
                """,
                values,
            )
        conn.commit()


# -----------------------------------------------------------------------------
# TTN parsing helpers
# -----------------------------------------------------------------------------
def require_bearer_token(req) -> bool:
    if not TTN_WEBHOOK_TOKEN:
        return True
    auth = req.headers.get("Authorization", "")
    return auth == f"Bearer {TTN_WEBHOOK_TOKEN}"


def parse_iso8601(value: Optional[str]) -> Optional[datetime]:
    if not value:
        return None
    try:
        return datetime.fromisoformat(value.replace("Z", "+00:00"))
    except Exception:
        return None


def extract_ttn_fields(payload: Dict[str, Any]) -> Tuple[Dict[str, Any], Optional[str]]:
    end_device_ids = payload.get("end_device_ids", {}) or {}
    application_ids = end_device_ids.get("application_ids", {}) or {}
    uplink_message = payload.get("uplink_message", {}) or {}
    decoded_payload = uplink_message.get("decoded_payload", {}) or {}

    gps_fix = decoded_payload.get("gps_fix")
    lat = decoded_payload.get("latitude")
    lon = decoded_payload.get("longitude")
    hdop = decoded_payload.get("hdop")
    observed_at = decoded_payload.get("timestamp")

    location = payload.get("location") or uplink_message.get("locations", {}) or {}
    if (lat is None or lon is None) and isinstance(location, dict):
        lat = location.get("latitude", lat)
        lon = location.get("longitude", lon)

    if gps_fix is False:
        return (
            {
                "ttn_device_id": end_device_ids.get("device_id"),
                "ttn_application_id": application_ids.get("application_id"),
                "gps_fix": False,
                "lat": None,
                "lon": None,
                "hdop": float(hdop) if hdop is not None else None,
                "date_observed": parse_iso8601(observed_at) or parse_iso8601(payload.get("received_at")),
                "decoded_payload": decoded_payload,
            },
            "gps_fix_false",
        )

    if lat is None or lon is None:
        return (
            {
                "ttn_device_id": end_device_ids.get("device_id"),
                "ttn_application_id": application_ids.get("application_id"),
                "gps_fix": gps_fix,
                "lat": None,
                "lon": None,
                "hdop": float(hdop) if hdop is not None else None,
                "date_observed": parse_iso8601(observed_at) or parse_iso8601(payload.get("received_at")),
                "decoded_payload": decoded_payload,
            },
            "missing_coordinates",
        )

    try:
        return (
            {
                "ttn_device_id": end_device_ids.get("device_id"),
                "ttn_application_id": application_ids.get("application_id"),
                "gps_fix": True if gps_fix is None else bool(gps_fix),
                "lat": float(lat),
                "lon": float(lon),
                "hdop": float(hdop) if hdop is not None else None,
                "date_observed": parse_iso8601(observed_at) or parse_iso8601(payload.get("received_at")),
                "decoded_payload": decoded_payload,
            },
            None,
        )
    except (TypeError, ValueError):
        return (
            {
                "ttn_device_id": end_device_ids.get("device_id"),
                "ttn_application_id": application_ids.get("application_id"),
                "gps_fix": gps_fix,
                "lat": None,
                "lon": None,
                "hdop": float(hdop) if hdop is not None else None,
                "date_observed": parse_iso8601(observed_at) or parse_iso8601(payload.get("received_at")),
                "decoded_payload": decoded_payload,
            },
            "non_numeric_coordinates",
        )


# -----------------------------------------------------------------------------
# Reverse geocode + validation
# -----------------------------------------------------------------------------
def reverse_geocode(lat: float, lon: float) -> Dict[str, Any]:
    logger.info("Calling Nominatim lat=%s lon=%s", lat, lon)
    started = time.time()
    resp = requests.get(
        NOMINATIM_URL,
        params={
            "lat": lat,
            "lon": lon,
            "format": "jsonv2",
            "addressdetails": 1,
            "zoom": 18,
        },
        headers={"User-Agent": "replit-ttn-pothole-app/1.0"},
        timeout=20,
    )
    elapsed_ms = round((time.time() - started) * 1000, 1)
    logger.info("Nominatim response status=%s elapsed_ms=%s", resp.status_code, elapsed_ms)
    resp.raise_for_status()
    return resp.json()


def is_valid_nyc_street_address(geo: Dict[str, Any]) -> Tuple[bool, str]:
    address = geo.get("address", {}) or {}
    display = str(geo.get("display_name") or "")

    try:
        lat = float(geo.get("lat", 0))
        lon = float(geo.get("lon", 0))
    except (TypeError, ValueError):
        return False, "invalid_geocode_coordinates"

    if not (40.4774 <= lat <= 40.9176 and -74.2591 <= lon <= -73.7004):
        return False, "not_in_nyc"

    borough_raw = (
        address.get("city_district")
        or address.get("suburb")
        or address.get("borough")
        or address.get("city")
        or address.get("town")
        or ""
    )

    borough_found = False
    for key in BOROUGH_MAP:
        if key.lower() in str(borough_raw).lower():
            borough_found = True
            break

    if not borough_found:
        return False, "unknown_borough"

    house_number = address.get("house_number")
    street = address.get("road") or address.get("pedestrian") or address.get("footway")

    if not street:
        return False, "not_street_address"

    if HIGHWAY_PATTERNS.search(str(street)) or HIGHWAY_PATTERNS.search(display):
        return False, "highway_or_parkway"

    if not house_number:
        return False, "missing_house_number"

    return True, "ok"


# -----------------------------------------------------------------------------
# Anchor Browser submission
# -----------------------------------------------------------------------------
def normalize_borough_for_prompt(geo: Dict[str, Any]) -> str:
    address = geo.get("address", {}) or {}
    borough_raw = (
        address.get("city_district")
        or address.get("suburb")
        or address.get("borough")
        or address.get("city")
        or address.get("town")
        or ""
    )

    raw = str(borough_raw).strip()
    for key, canonical in BOROUGH_MAP.items():
        if key.lower() in raw.lower():
            return canonical
    return raw


def get_object_storage_client() -> Client:
    return Client()


def save_screenshot_to_app_storage(
    screenshot_data: bytes,
    defect_id: Optional[str],
    session_id: str,
) -> Dict[str, Optional[str]]:
    date_part = datetime.now(timezone.utc).strftime("%Y%m%d")
    defect_part = defect_id or "unknown"
    object_name = (
        f"pothole-confirmations/{date_part}/"
        f"pothole_confirmation_{date_part}_{defect_part}_{session_id}.png"
    )
    client = get_object_storage_client()
    client.upload_from_bytes(object_name, screenshot_data)
    return {"screenshot_object_name": object_name}


def build_anchor_prompt(geo: Dict[str, Any], observed_at: Optional[datetime], raw_lat: float, raw_lon: float) -> str:
    address = geo.get("address", {}) or {}
    house_number = str(address.get("house_number") or "").strip()
    street = str(
        address.get("road") or address.get("pedestrian") or address.get("footway") or ""
    ).strip()
    borough = normalize_borough_for_prompt(geo)
    lat_long = f"{raw_lat:.6f}, {raw_lon:.6f}"

    if observed_at:
        observed_str = observed_at.strftime("%m/%d/%Y")
    else:
        observed_str = datetime.now(timezone.utc).strftime("%m/%d/%Y")

    contact_bits = [
        f"First name: {CONTACT_FIRST_NAME}",
        f"Last name: {CONTACT_LAST_NAME}",
    ]
    if CONTACT_EMAIL:
        contact_bits.append(f"Email: {CONTACT_EMAIL}")
    contact_bits.append(f"Date detected: {observed_str}")

    return (
        "Report a pothole using the form at "
        "https://a841-dotvweb01.nyc.gov/potholeformph/ViewController/CreateComplaint.aspx. "
        f"Enter the following contact information: {'; '.join(contact_bits)}. "
        "Hit the submit button and continue to the next screen, titled 'Pothole Details.' "
        "Select the 'Address' radio button for location type. "
        f"Select '{borough}' for all borough drop-downs. "
        f"House Number: '{house_number}', On Street: '{street}'. "
        f"For Specific Location, provide the following latitude / longitude: {lat_long}. "
        "Use that exact latitude / longitude text in the Specific Location field. "
        "Hit submit again. On the confirmation screen, extract the Defect ID shown. "
        "Do NOT close the browser or navigate away from the confirmation page."
    )


def make_json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if isinstance(value, datetime):
        return value.isoformat()
    if isinstance(value, dict):
        return {str(k): make_json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set)):
        return [make_json_safe(v) for v in value]
    if hasattr(value, "model_dump"):
        try:
            return make_json_safe(value.model_dump())
        except Exception:
            pass
    if hasattr(value, "__dict__"):
        try:
            return make_json_safe(vars(value))
        except Exception:
            pass
    return str(value)


def submit_to_anchor(
    geo: Dict[str, Any],
    observed_at: Optional[datetime],
    raw_lat: float,
    raw_lon: float,
    event_id: Optional[str] = None,
) -> Dict[str, Any]:
    if not ANCHORBROWSER_API_KEY:
        raise RuntimeError("ANCHORBROWSER_API_KEY is not set")

    task_prompt = build_anchor_prompt(geo, observed_at, raw_lat, raw_lon)
    logger.info("Creating Anchor session event_id=%s", event_id)
    anchor_client = Anchorbrowser(api_key=ANCHORBROWSER_API_KEY)

    session = anchor_client.sessions.create()
    session_id = session.data.id
    logger.info("Anchor session created event_id=%s session_id=%s", event_id, session_id)

    execution_step_logs = []

    def on_agent_step(execution_step):
        safe_step = make_json_safe(execution_step)
        execution_step_logs.append(safe_step)
        log_event(
            logging.INFO,
            "Anchor step",
            event_id=event_id,
            session_id=session_id,
            step=safe_step,
        )

    started = time.time()
    logger.info("Starting Anchor task event_id=%s session_id=%s", event_id, session_id)
    structured_result = anchor_client.agent.task(
        task_prompt,
        session_id=session_id,
        task_options={
            "on_agent_step": on_agent_step,
            "output_schema": DefectResult.model_json_schema(),
        },
    )
    elapsed_ms = round((time.time() - started) * 1000, 1)
    logger.info(
        "Anchor task finished event_id=%s session_id=%s elapsed_ms=%s",
        event_id,
        session_id,
        elapsed_ms,
    )

    safe_structured_result = make_json_safe(structured_result)
    defect_id, defect_summary = extract_anchor_result(safe_structured_result)

    screenshot_captured = False
    screenshot_error = None
    screenshot_object_name = None
    notification_result = None

    try:
        logger.info("Capturing screenshot event_id=%s session_id=%s", event_id, session_id)
        screenshot = anchor_client.tools.screenshot_webpage(session_id=session_id)
        screenshot_data = screenshot.read()
        if isinstance(screenshot_data, bytes) and screenshot_data:
            storage_result = save_screenshot_to_app_storage(
                screenshot_data=screenshot_data,
                defect_id=defect_id,
                session_id=session_id,
            )
            screenshot_object_name = storage_result.get("screenshot_object_name")
            screenshot_captured = True
            log_event(
                logging.INFO,
                "Screenshot uploaded",
                event_id=event_id,
                session_id=session_id,
                screenshot_object_name=screenshot_object_name,
            )

            if defect_id:
                try:
                    notification_result = send_ntfy_notification(
                        event_id=event_id,
                        defect_id=defect_id,
                        lat=raw_lat,
                        lon=raw_lon,
                        geo=geo,
                        screenshot_data=screenshot_data,
                        screenshot_object_name=screenshot_object_name,
                    )
                    log_event(
                        logging.INFO,
                        "ntfy notification sent",
                        event_id=event_id,
                        session_id=session_id,
                        topic=notification_result.get("topic"),
                        attachment_sent=notification_result.get("attachment_sent"),
                    )
                except Exception as exc:
                    notification_result = {
                        "sent": False,
                        "error": str(exc),
                        "topic": NTFY_TOPIC,
                    }
                    log_event(
                        logging.WARNING,
                        "ntfy notification failed",
                        event_id=event_id,
                        session_id=session_id,
                        error=str(exc),
                    )
        else:
            screenshot_error = "Anchor screenshot tool returned no PNG bytes"
            log_event(
                logging.WARNING,
                "Screenshot returned no bytes",
                event_id=event_id,
                session_id=session_id,
            )
    except Exception as exc:
        screenshot_error = str(exc)
        log_event(
            logging.WARNING,
            "Screenshot capture failed",
            event_id=event_id,
            session_id=session_id,
            error=screenshot_error,
        )

    if defect_id and notification_result is None:
        try:
            notification_result = send_ntfy_notification(
                event_id=event_id,
                defect_id=defect_id,
                lat=raw_lat,
                lon=raw_lon,
                geo=geo,
                screenshot_data=None,
                screenshot_object_name=screenshot_object_name,
            )
            log_event(
                logging.INFO,
                "ntfy notification sent without attachment",
                event_id=event_id,
                session_id=session_id,
                topic=notification_result.get("topic"),
            )
        except Exception as exc:
            notification_result = {
                "sent": False,
                "error": str(exc),
                "topic": NTFY_TOPIC,
            }
            log_event(
                logging.WARNING,
                "ntfy notification failed",
                event_id=event_id,
                session_id=session_id,
                error=str(exc),
            )

    return {
        "session_id": session_id,
        "task_prompt": task_prompt,
        "structured_result": safe_structured_result,
        "defect_id": defect_id,
        "summary": defect_summary,
        "agent_steps": execution_step_logs,
        "screenshot_captured": screenshot_captured,
        "screenshot_error": screenshot_error,
        "screenshot_object_name": screenshot_object_name,
        "notification": notification_result,
        "raw_lat": raw_lat,
        "raw_lon": raw_lon,
    }


def extract_anchor_result(anchor_response: Any) -> Tuple[Optional[str], Optional[str]]:
    defect_id: Optional[str] = None
    defect_summary: Optional[str] = None

    if isinstance(anchor_response, dict):
        defect_id_value = (
            anchor_response.get("defect_id")
            or anchor_response.get("id")
            or anchor_response.get("request_id")
        )
        defect_summary_value = (
            anchor_response.get("summary")
            or anchor_response.get("status")
            or anchor_response.get("message")
        )
        defect_id = str(defect_id_value) if defect_id_value else None
        defect_summary = str(defect_summary_value) if defect_summary_value else None
        return defect_id, defect_summary

    if isinstance(anchor_response, str):
        try:
            parsed = ast.literal_eval(anchor_response)
            if isinstance(parsed, dict):
                defect_id_value = parsed.get("defect_id")
                defect_summary_value = parsed.get("summary")
                defect_id = str(defect_id_value) if defect_id_value else None
                defect_summary = str(defect_summary_value) if defect_summary_value else None
                return defect_id, defect_summary
        except Exception:
            return None, None

    return None, None



def format_notification_address(geo: Dict[str, Any]) -> str:
    # display_name = str(geo.get("display_name") or "").strip()
    # if display_name:
    #     return display_name

    address = geo.get("address", {}) or {}
    house = address.get("house_number")
    road = address.get("road") or address.get("pedestrian") or address.get("footway")

    state = address.get("state")
    postcode = address.get("postcode")

    # Combine house number + road without comma
    street_address = " ".join(str(x).strip() for x in [house, road] if x)

    # Combine state + zip without comma
    state_and_zip = " ".join(str(x).strip() for x in [state, postcode] if x)
    
    parts = [
        street_address,
        address.get("suburb") or address.get("city_district"),
        #address.get("city") or address.get("town") or address.get("borough"), # borough seems to live within 'suburb'
        state_and_zip
    ]
    
    return ", ".join(str(part).strip() for part in parts if part)
    

def ntfy_headers(extra_headers: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    headers: Dict[str, str] = {}
    if NTFY_API_KEY:
        headers["Authorization"] = f"Bearer {NTFY_API_KEY}"
    if extra_headers:
        headers.update(extra_headers)
    return headers


def send_ntfy_notification(
    *,
    event_id: Optional[str],
    defect_id: str,
    lat: float,
    lon: float,
    geo: Dict[str, Any],
    screenshot_data: Optional[bytes] = None,
    screenshot_object_name: Optional[str] = None,
) -> Dict[str, Any]:
    if not NTFY_TOPIC:
        return {"sent": False, "reason": "missing_topic"}

    address_text = format_notification_address(geo)
    message_lines = [
        "New pothole report submitted",
        f"Defect ID: {defect_id}",
        f"Latitude/Longitude: {lat:.6f}, {lon:.6f}",
        f"Geocoded address: {address_text}",
    ]
    if screenshot_object_name:
        message_lines.append(f"Screenshot object: {screenshot_object_name}")

    topic_url = f"{NTFY_URL}/{NTFY_TOPIC}"
    text_resp = requests.post(
        topic_url,
        data="\n".join(message_lines).encode("utf-8"),
        headers=ntfy_headers(
            {
                "Title": f"Pothole submitted: {defect_id}",
                "Tags": "warning,construction",
                "Priority": "default",
                "Markdown": "yes",
            }
        ),
        timeout=20,
    )
    text_resp.raise_for_status()

    attachment_sent = False
    if screenshot_data:
        attachment_resp = requests.put(
            topic_url,
            data=screenshot_data,
            headers=ntfy_headers(
                {
                    "Filename": f"pothole_confirmation_{defect_id}.png",
                    "Title": f"Pothole screenshot: {defect_id}",
                    "Tags": "camera,construction",
                }
            ),
            timeout=30,
        )
        attachment_resp.raise_for_status()
        attachment_sent = True

    return {
        "sent": True,
        "attachment_sent": attachment_sent,
        "topic": NTFY_TOPIC,
        "topic_url": topic_url,
        "screenshot_object_name": screenshot_object_name,
    }


# -----------------------------------------------------------------------------
# Background processing
# -----------------------------------------------------------------------------
def process_event_async(event_id: str, payload: Dict[str, Any]) -> None:
    log_event(logging.INFO, "Background processing started", event_id=event_id)

    event = get_event_by_id(event_id)
    if not event:
        log_event(logging.ERROR, "Event missing in database before processing", event_id=event_id)
        return

    if event.get("status") in TERMINAL_STATUSES:
        log_event(
            logging.INFO,
            "Skipping processing for terminal status",
            event_id=event_id,
            status=event.get("status"),
        )
        return

    parsed, parse_error = extract_ttn_fields(payload)

    merged_event = {
        **event,
        **parsed,
        "event_id": event_id,
        "received_payload": payload,
        "status": "processing",
        "error": None,
    }
    upsert_event(merged_event)

    log_event(logging.INFO, "Event marked processing", event_id=event_id)

    if parse_error == "gps_fix_false":
        merged_event["status"] = "no_gps_fix"
        merged_event["error"] = "Device reported gps_fix=false"
        upsert_event(merged_event)
        log_event(logging.WARNING, "No GPS fix", event_id=event_id)
        return

    if parse_error:
        merged_event["status"] = "invalid_ttn_payload"
        merged_event["error"] = parse_error
        upsert_event(merged_event)
        log_event(logging.WARNING, "Invalid TTN payload", event_id=event_id, parse_error=parse_error)
        return

    lat = merged_event.get("lat")
    lon = merged_event.get("lon")
    date_observed = merged_event.get("date_observed")

    if not isinstance(lat, (int, float)) or not isinstance(lon, (int, float)):
        merged_event["status"] = "invalid_ttn_payload"
        merged_event["error"] = "lat/lon were not numeric after parsing"
        upsert_event(merged_event)
        log_event(logging.WARNING, "Coordinates not numeric after parsing", event_id=event_id, lat=lat, lon=lon)
        return

    if date_observed is not None and not isinstance(date_observed, datetime):
        merged_event["status"] = "invalid_ttn_payload"
        merged_event["error"] = "date_observed was not a datetime after parsing"
        upsert_event(merged_event)
        log_event(logging.WARNING, "Invalid observed date type", event_id=event_id, date_observed=date_observed)
        return

    try:
        log_event(logging.INFO, "Reverse geocoding started", event_id=event_id, lat=lat, lon=lon)
        geo = reverse_geocode(lat, lon)
        merged_event["geocode"] = geo
        merged_event["resolved_address"] = geo.get("address")
        upsert_event(merged_event)

        log_event(
            logging.INFO,
            "Reverse geocoding completed",
            event_id=event_id,
            lat=lat,
            lon=lon,
            display_name=geo.get("display_name"),
            address=geo.get("address"),
        )

        valid, reason = is_valid_nyc_street_address(geo)
        if not valid:
            merged_event["status"] = "not_valid_nyc_street_address"
            merged_event["error"] = reason
            upsert_event(merged_event)
            log_event(logging.WARNING, "Rejected address", event_id=event_id, reason=reason, address=geo.get("address"))
            return

        log_event(logging.INFO, "Anchor submission started", event_id=event_id, lat=lat, lon=lon)
        anchor_response = submit_to_anchor(
            geo=geo,
            observed_at=date_observed,
            raw_lat=lat,
            raw_lon=lon,
            event_id=event_id,
        )
        merged_event["anchor"] = anchor_response

        if isinstance(anchor_response, dict):
            merged_event["task_prompt"] = anchor_response.get("task_prompt")
            merged_event["screenshot_object_name"] = anchor_response.get("screenshot_object_name")

        defect_id, defect_summary = extract_anchor_result(anchor_response)
        merged_event["defect_id"] = defect_id
        merged_event["defect_summary"] = defect_summary

        if defect_id:
            merged_event["status"] = "submitted"
            merged_event["error"] = None
            upsert_event(merged_event)
            log_event(
                logging.INFO,
                "Anchor submission completed",
                event_id=event_id,
                defect_id=defect_id,
                defect_summary=defect_summary,
                screenshot_object_name=merged_event.get("screenshot_object_name"),
            )
        else:
            merged_event["status"] = "anchor_result_unparsed"
            merged_event["error"] = "Anchor response did not include a recognizable defect ID"
            upsert_event(merged_event)
            log_event(
                logging.ERROR,
                "Anchor result unparsed",
                event_id=event_id,
                anchor_response=anchor_response,
            )

    except requests.HTTPError as exc:
        response_text = exc.response.text if exc.response is not None else str(exc)
        merged_event["status"] = (
            "anchor_task_failed" if merged_event.get("resolved_address") else "reverse_geocode_failed"
        )
        merged_event["error"] = response_text[:5000]
        upsert_event(merged_event)
        logger.exception("HTTP error during processing event_id=%s", event_id)

    except Exception as exc:
        merged_event["status"] = "task_failed"
        merged_event["error"] = str(exc)[:5000]
        upsert_event(merged_event)
        logger.exception("Unhandled exception during processing event_id=%s", event_id)


# -----------------------------------------------------------------------------
# Routes
# -----------------------------------------------------------------------------
@app.get("/")
def index():
    return jsonify({"ok": True, "service": "ttn-pothole-webhook"}), 200


@app.get("/events/<event_id>")
def get_event(event_id: str):
    row = get_event_by_id(event_id)

    if not row:
        return jsonify({"error": "not_found"}), 404

    for key in ("created_at", "updated_at", "date_observed"):
        value = row.get(key)
        if isinstance(value, datetime):
            row[key] = value.isoformat()

    return jsonify(row), 200


@app.post("/ttn/uplink")
def ttn_uplink():
    if not require_bearer_token(request):
        logger.warning("Unauthorized TTN webhook request")
        return jsonify({"error": "unauthorized"}), 401

    payload = request.get_json(silent=True) or {}
    event_id = compute_event_id(payload)

    end_device_ids = payload.get("end_device_ids", {}) or {}
    uplink_message = payload.get("uplink_message", {}) or {}
    decoded_payload = uplink_message.get("decoded_payload", {}) or {}

    log_event(
        logging.INFO,
        "Webhook received",
        event_id=event_id,
        device_id=end_device_ids.get("device_id"),
        application_id=(end_device_ids.get("application_ids", {}) or {}).get("application_id"),
        f_cnt=uplink_message.get("f_cnt"),
        gps_fix=decoded_payload.get("gps_fix"),
        lat=decoded_payload.get("latitude"),
        lon=decoded_payload.get("longitude"),
    )

    existing_event = get_event_by_id(event_id)
    if existing_event:
        log_event(
            logging.INFO,
            "Duplicate webhook ignored",
            event_id=event_id,
            status=existing_event.get("status"),
        )
        return jsonify(build_response_payload(existing_event, deduplicated=True)), 200

    parsed, parse_error = extract_ttn_fields(payload)

    event = {
        "event_id": event_id,
        "status": "queued",
        "received_payload": payload,
        "decoded_payload": parsed.get("decoded_payload"),
        "geocode": None,
        "resolved_address": None,
        "anchor": None,
        "defect_id": None,
        "defect_summary": None,
        "task_prompt": None,
        "screenshot_object_name": None,
        "error": None,
        "lat": parsed.get("lat"),
        "lon": parsed.get("lon"),
        "hdop": parsed.get("hdop"),
        "gps_fix": parsed.get("gps_fix"),
        "date_observed": parsed.get("date_observed"),
        "ttn_device_id": parsed.get("ttn_device_id"),
        "ttn_application_id": parsed.get("ttn_application_id"),
    }

    upsert_event(event)

    observed_at_value = event.get("date_observed")
    observed_at_log = observed_at_value.isoformat() if isinstance(observed_at_value, datetime) else observed_at_value

    log_event(
        logging.INFO,
        "Event queued",
        event_id=event_id,
        parse_error=parse_error,
        lat=event.get("lat"),
        lon=event.get("lon"),
        observed_at=observed_at_log,
    )

    worker = Thread(target=process_event_async, args=(event_id, payload), daemon=True)
    worker.start()

    return jsonify(build_response_payload(event)), 200


if __name__ == "__main__":
    logger.info("Initializing database")
    init_db()
    port = int(os.environ.get("PORT", "3000"))
    logger.info("Starting app on 0.0.0.0:%s", port)
    app.run(host="0.0.0.0", port=port)