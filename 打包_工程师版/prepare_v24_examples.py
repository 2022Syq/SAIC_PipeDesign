"""Upgrade only the copied delivery examples, never historical source results."""
import json
from pathlib import Path
import sys

folder=Path(sys.argv[1]).resolve()
path=folder/"multi_pipe_config_20261010.json"
if path.is_file():
    data=json.loads(path.read_text(encoding="utf-8-sig"))
    for pipe in data.get("pipes",[]):
        for entry in pipe.get("pipe_segments",[]):
            entry["min_length_mm"]=max(100.,float(entry.get("min_length_mm",100)))
            entry["hose_length_mm"]=max(entry["min_length_mm"],float(entry.get("hose_length_mm",100)))
            entry["length_options_mm"]=[entry["min_length_mm"]]
        values=pipe.get("engineering_parameters",{})
        if "hose_length_minimum" in values:
            values["hose_length_minimum"]=max(100.,float(values["hose_length_minimum"]))
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding="utf-8")
