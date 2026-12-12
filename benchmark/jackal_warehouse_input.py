"""Verify the separately recorded warehouse/serpentine seed-74 artifact."""
from dataclasses import dataclass
import hashlib
import json


@dataclass(frozen=True)
class WarehousePin:
    events: str
    recording: str
    provenance: str
    metadata: str
    capture_head: str


PIN = WarehousePin(
    "716935cdd32b55f6f7959b19fdc6bc40155f1daa2737ce0148c09c07d52f8358",
    "30e34d098be94bb2c7233dea8ef47b91615d7003cca97c1135b640c45564b567",
    "c5c3422d419d611753db6782399bbd4714b52d37ad4cf3baf27e8a51e193ed61",
    "d59db3893e485512dcecd2db996c233b9144e2a65067827dfa0aa3dcc0662657",
    "314fc1ce153db13d5458c7cd2ac5ca246ca81345",
)


def verify(source, directory, pin=PIN):
    rec = directory / "recording.json"
    provenance = directory / "capture-provenance.json"
    metadata = source.with_suffix(".json")
    for p, key in ((source, pin.events), (rec, pin.recording),
                   (provenance, pin.provenance), (metadata, pin.metadata)):
        if hashlib.sha256(p.read_bytes()).hexdigest() != key:
            raise ValueError(p.name + " digest mismatch")
    c = json.loads(rec.read_text())
    v = json.loads(provenance.read_text())
    m = json.loads(metadata.read_text())
    if not all(x["robot"] == "jackal" and x["seed"] == 74 for x in (c, v, m)):
        raise ValueError("wrong robot/seed")
    if not (c["pass"] is c["route_mode"] is c["completed"] is True):
        raise ValueError("not a completed routed recording")
    if (v["world"], v["route"], v["source_commit"]) != ("warehouse", "serpentine", pin.capture_head):
        raise ValueError("wrong capture world, route or revision")
    if v["recording_report_sha256"] != pin.recording or m["recording_sha256"] != pin.recording or m["events_sha256"] != pin.events:
        raise ValueError("uncoupled events/recording metadata")
