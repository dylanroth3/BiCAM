#!/usr/bin/env python3
"""Makes tests/data/fusion_layout.json and fusion_layout.tools: a small tool library laid out as Fusion 360
exports its own, with made-up tools in it. The .tools file is the same library zipped, as Fusion zips it.

Run from the repository's folder: python3 tests/data/make_fusion.py
The files it makes are kept in the repository, so the tests need no Python."""
import json, os, zipfile

def tool(kind, description, unit="millimeters", number=1, **geometry):
    return {
        "BMC": "carbide",
        "GRADE": "Mill Generic",
        "description": description,
        "geometry": dict({"CSP": False, "HAND": True, "NOF": 3, "NT": 1}, **geometry),
        "guid": "00000000-0000-0000-0000-%012d" % number,
        "post-process": {"break-control": False, "comment": "", "diameter-offset": number, "length-offset": number, "live": True, "manual-tool-change": False, "number": number, "turret": 0},
        "product-id": "PID-%d" % number,
        "product-link": "",
        "start-values": {"presets": [{"guid": "p", "name": "Default", "n": 10000, "v_f": 500}]},
        "type": kind,
        "unit": unit,
        "vendor": "Made up",
    }

mill = dict(LB=30.0, LCF=22.0, OAL=72.0, SFDM=10.0)
data = [
    tool("flat end mill", "10 FLAT 3FL", number=1, DC=10.0, RE=0.0, TA=0.0, **{"shoulder-length": 25.0}, **mill),
    tool("ball end mill", "6 BALL", number=2, DC=6.0, RE=3.0, LB=20.0, LCF=12.0, OAL=57.0, SFDM=6.0),
    tool("bull nose end mill", "12 BULL R1", number=3, DC=12.0, RE=1.0, LB=40.0, LCF=26.0, OAL=83.0, SFDM=12.0),
    # a chamfer mill's angle is the lean of one side: 45 for a 90 degree tool
    tool("chamfer mill", "12 CHAMFER 90", number=4, DC=12.0, TA=45.0, LB=25.0, LCF=6.0, OAL=70.0, SFDM=12.0, **{"tip-diameter": 0.0}),
    tool("face mill", "50 FACE", number=5, DC=50.0, RE=0.8, TA=0.0, LB=40.0, LCF=10.0, OAL=60.0, SFDM=22.0),
    tool("tapered mill", "6 TAPER 3 DEG", number=6, DC=6.0, RE=0.5, TA=3.0, LB=30.0, LCF=20.0, OAL=75.0, SFDM=8.0),
    tool("radius mill", "R2 CORNER ROUND", number=7, DC=10.0, RE=2.0, LB=20.0, LCF=4.0, OAL=60.0, SFDM=10.0),
    tool("dovetail mill", "20 DOVETAIL", number=8, DC=20.0, TA=30.0, LB=25.0, LCF=6.0, OAL=70.0, SFDM=10.0),
    tool("lollipop mill", "8 LOLLIPOP", number=9, DC=8.0, RE=4.0, LB=40.0, LCF=6.0, OAL=80.0, SFDM=6.0),
    tool("slot mill", "25 X 4 SLOT", number=10, DC=25.0, LB=30.0, LCF=4.0, OAL=80.0, SFDM=10.0),
    tool("thread mill", "M10 X 1.5 THREAD MILL", number=11, DC=7.9, TP=1.5, LB=25.0, LCF=15.0, OAL=64.0, SFDM=8.0),
    # a drill's angle is across its point
    tool("drill", "6.8 DRILL", number=12, DC=6.8, SIG=135.0, LB=45.0, LCF=40.0, OAL=90.0, SFDM=6.8),
    tool("spot drill", "10 SPOT 90", number=13, DC=10.0, SIG=90.0, LB=25.0, LCF=5.0, OAL=70.0, SFDM=10.0),
    tool("center drill", "3.15 CENTRE DRILL", number=14, DC=8.0, SIG=60.0, LB=10.0, LCF=4.0, OAL=50.0, SFDM=8.0),
    tool("counter bore", "M8 COUNTERBORE", number=15, DC=15.0, LB=30.0, LCF=12.0, OAL=100.0, SFDM=12.0),
    tool("counter sink", "16 COUNTERSINK 90", number=16, DC=16.0, SIG=90.0, LB=20.0, LCF=8.0, OAL=60.0, SFDM=10.0),
    tool("reamer", "10 H7 REAMER", number=17, DC=10.0, LB=40.0, LCF=30.0, OAL=130.0, SFDM=10.0),
    tool("boring bar", "20 BORING BAR", number=18, DC=20.0, LB=60.0, LCF=10.0, OAL=120.0, SFDM=16.0),
    tool("tap right hand", "M8 X 1.25 TAP", number=19, DC=8.0, TP=1.25, LB=30.0, LCF=20.0, OAL=90.0, SFDM=6.0),
    tool("tap left hand", "M6 TAP LH", number=20, DC=6.0, TP=1.0, LB=25.0, LCF=15.0, OAL=80.0, SFDM=4.5),
    tool("probe", "6 PROBE", number=21, DC=6.0, LB=50.0, LCF=6.0, OAL=100.0, SFDM=4.0),
    # a type this program has no name for, told by its words; and one told by nothing
    tool("form mill", "FORM CUTTER", number=22, DC=12.0, LB=30.0, LCF=10.0, OAL=70.0, SFDM=12.0),
    tool("back chamfer deburr", "6 BACK CHAMFER", number=23, DC=6.0, TA=45.0, LB=30.0, LCF=3.0, OAL=60.0, SFDM=4.0),
    # filed as a flat end mill, with a corner radius: it is a bull nose
    tool("flat end mill", "8 FLAT R0.5", number=24, DC=8.0, RE=0.5, LB=25.0, LCF=19.0, OAL=63.0, SFDM=8.0),
    # in inches
    tool("flat end mill", "1/2 FLAT 4FL", unit="inches", number=25, DC=0.5, RE=0.0, LB=1.5, LCF=1.25, OAL=3.0, SFDM=0.5),
    # with no description, which takes its product's number; and with no diameter, which is left out
    tool("flat end mill", "", number=26, DC=5.0, LB=18.0, LCF=13.0, OAL=57.0, SFDM=6.0),
    tool("flat end mill", "NOTHING TO GO BY", number=27, LB=18.0),
    # two called the same, as a library's tools often are: told apart here by their size and type
    tool("flat end mill", "STUB", number=32, DC=3.0, RE=0.0, LB=15.0, LCF=5.0, OAL=38.0, SFDM=3.0),
    tool("ball end mill", "STUB", number=33, DC=3.0, RE=1.5, LB=15.0, LCF=5.0, OAL=38.0, SFDM=3.0),
    # and two called the same that are one size and type, which putting those before the name would not tell apart
    tool("drill", "JOBBER", number=34, DC=5.0, SIG=118.0, LB=40.0, LCF=30.0, OAL=86.0, SFDM=5.0),
    tool("drill", "JOBBER", number=35, DC=5.0, SIG=118.0, LB=60.0, LCF=50.0, OAL=110.0, SFDM=5.0),
    # what is not a mill's cutting tool
    tool("turning general", "OD ROUGH RIGHT", number=28, DC=0.0),
    tool("turning grooving", "OD GROOVE 3", number=29, DC=0.0),
    {"description": "ER32 HOLDER", "guid": "h", "segments": [{"height": 40.0, "lower-diameter": 32.0, "upper-diameter": 50.0}], "type": "holder", "unit": "millimeters", "vendor": "Made up"},
    tool("laser cutter", "LASER HEAD", number=30, DC=0.2),
    tool("waterjet", "WATERJET HEAD", number=31, DC=1.0),
]
# (a holder of its own on a tool, as Fusion writes it: not brought in)
data[0]["holder"] = {"description": "ER16", "guid": "h1", "segments": [{"height": 30.0, "lower-diameter": 28.0, "upper-diameter": 40.0}], "type": "holder", "unit": "millimeters"}

here = os.path.dirname(os.path.abspath(__file__))
text = json.dumps({"data": data, "version": 16}, indent=4)
with open(os.path.join(here, "fusion_layout.json"), "w") as f:
    f.write(text)
path = os.path.join(here, "fusion_layout.tools")
if os.path.exists(path):
    os.remove(path)
with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr(zipfile.ZipInfo("tools.json", date_time=(2026, 12, 17, 0, 0, 0)), text, zipfile.ZIP_DEFLATED)
print(len(data), "entries;", os.path.getsize(path), "bytes zipped")
