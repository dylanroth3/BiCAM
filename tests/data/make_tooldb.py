#!/usr/bin/env python3
"""Makes tests/data/mastercam_layout.tooldb: a small tool library laid out as Mastercam lays its own out
(the tables and columns of a library made with Mastercam 2022, read 2026-12-17), with made-up tools in it.

Run from the repository's folder: python3 tests/data/make_tooldb.py
The file it makes is kept in the repository, so the tests need no Python."""
import hashlib, os, sqlite3

TABLES = ['CREATE TABLE [_Header] (\n\t[id] GUID, \n\t[version] INT, \n\t[DataVersion] INT, \n\tCONSTRAINT[sqlite_autoindex__Header_1] PRIMARY KEY ([id]))', 'CREATE TABLE [TlAssemblyItem] (\n\t[ID] GUID,\n\t[CatalogID] VARCHAR,\n\t[GeometryFile] VARCHAR,\n\t[IsMetric] BOOL,\n\t[Location] VARCHAR,\n\t[TlToolMaterialID] GUID,\n\t[TlToolTypeID] GUID,\n\t[TlManufacturerID] GUID,\n\t[Name] VARCHAR,\n\t[Description] VARCHAR,\n\t[Quantity] INT,\n\t[ThruCoolant] BOOL,\n\t[IsCatalogItem] BOOL,\n\t[GaugeLength] DOUBLE,\n\t[GaugeDiameter] DOUBLE,\n\t[TlGraphicsFileCollectionID] GUID,\n\t[ModelFileID] GUID,\n\t[MachineSideConnectionID] GUID,\n\t[WorkpieceSideConnectionMapID] GUID,\n\t[MachineSideProjectionAdjustment] DOUBLE,\n\t[IsProjectionAdjustmentEditable] BOOL,\n\tCONSTRAINT[sqlite_autoindex_TlAssemblyItem_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlTool] (\n\t[ID] GUID NOT NULL, \n\t[OpToolInfo] BLOB, \n\t[ToolNumber] INT, \n\t[ToolStation] INT, \n\t[IsCustom] BOOL, \n\t[CustomDisplayType] INT, \n\t[TlAccessoryCollectionID] GUID, \n\tCONSTRAINT[sqlite_autoindex_TlTool_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolMill] (\n\t[ID] GUID NOT NULL,\n\t[MCToolType] INT,\n\t[DiameterOffsetNum] INT, \n\t[LengthOffsetNum] INT,\n\t[OverallLength] DOUBLE,\n\t[ShoulderLength] DOUBLE, \n\t[CuttingDepth] DOUBLE,\n\t[OverallDiameter] DOUBLE,\n\t[ArborDiameter] DOUBLE, \n\t[ShoulderDiameter] DOUBLE,\n\t[TlShankType] INT,\n\t[TaperLength] DOUBLE, \n\t[NeckDiameter] DOUBLE,\n\t[FluteCount] INT,\n\t[TlSpindleDir] INT, \n\t[TlHelixType] INT,\n\t[HelixAngle] DOUBLE,\n\t[RequiredPilotDiameter] DOUBLE,\n\t[IsVariablePitch] BOOL,\n\t[IsScalable] BOOL,\n\t[MfgToolCode] VARCHAR,\n\t[Chuck] VARCHAR,\n\t[ToolFileName] VARCHAR,\n\t[TlGradeID] GUID,\n\t[TlOpParamsID] GUID,\n\t[IsAcceleratedFinishing] BOOL,\n\tCONSTRAINT[sqlite_autoindex_TlToolMill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolEndmill] (\n\t[ID] GUID NOT NULL, \n\t[TipDiameter] DOUBLE, \n\t[TaperAngle] DOUBLE, \n\t[TlRadiusType] INT, \n\t[CornerRadius] DOUBLE, \n\t[ChamferLength] DOUBLE, \n\tCONSTRAINT[sqlite_autoindex_TlToolEndmill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolDrill] (\n\t[ID] GUID NOT NULL,\n\t[TipAngle] DOUBLE,\n\t[ShoulderAngle] DOUBLE,\n\t[CornerRadius] DOUBLE,\n\tCONSTRAINT[sqlite_autoindex_TlToolDrill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolReamer] (\n\t[ID] GUID,\n\t[TipAngle] DOUBLE, \n\t[ChamferLength] DOUBLE, \n\tCONSTRAINT[sqlite_autoindex_TlToolReamer_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolThreading] (\n\t[ID] GUID, \n\t[TipDiameter] DOUBLE, \n\t[TipAngle] DOUBLE, \n\t[TlRadiusType] INT, \n\t[CornerRadius] DOUBLE, \n\t[ThreadPitch] DOUBLE, \n\t[TlThreadShape] INT, \n\t[RootDiameter] DOUBLE, \n\t[ThreadAngle] DOUBLE, \n\t[NStarts] INT, \n\tCONSTRAINT[sqlite_autoindex_TlToolThreading_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolCenterDrill] (\n\t[ID] GUID,\n\t[DrillLength] DOUBLE,\n\t[DrillDiameter] DOUBLE,\n\tCONSTRAINT[sqlite_autoindex_TlToolCenterDrill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolCounterBore] (\n\t[ID] GUID,\n\t[PilotLength] DOUBLE, \n\t[PilotDiameter] DOUBLE, \n\tCONSTRAINT[sqlite_autoindex_TlToolCounterBore_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolBoring] (\n\t[ID] GUID,\n\t[TlRadiusType] INT,\n\t[TaperAngle] DOUBLE,\n\t[Shift] DOUBLE,\n\tCONSTRAINT[sqlite_autoindex_TlToolBoring_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolBarrelMill] (\n\t[ID] GUID,\n\t[BarrelLength] DOUBLE,\n\t[ProfileRadius] DOUBLE, \n\t[PrimaryCornerRadius] DOUBLE,\n\t[UpperRadius] DOUBLE,\n\t[TaperAngle] DOUBLE,\n\t[TipDiameter] DOUBLE, \n\tCONSTRAINT[sqlite_autoindex_TlToolBarrelMill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolFeedMill] (\n\t[ID] GUID, \n\t[TipDiameter] DOUBLE, \n\t[LowerRadius] DOUBLE, \n\t[UpperRadius] DOUBLE, \n\t[LowerTaperAngle] DOUBLE, \n\t[UpperTaperAngle] DOUBLE, \n\t[ReliefTaperAngle] DOUBLE, \n\tCONSTRAINT[sqlite_autoindex_TlToolFeedMill_1] PRIMARY KEY ([ID]))', 'CREATE TABLE [TlToolLathe] (\n\t[ID] GUID NOT NULL, \n\t[ToolClearanceAngle] FLOAT, \n\t[ToolRakeAngle] FLOAT, \n\t[ToolWidth] FLOAT, \n\t[ToolHeight] FLOAT, \n\t[HolderID] GUID, \n\t[InsertID] GUID, \n\t[MachineSideConnectionType] INT, \n\t[RequiresToolLocator] BOOL, \n\tCONSTRAINT[sqlite_autoindex_TlToolLathe_1] PRIMARY KEY ([ID]))']

here = os.path.dirname(os.path.abspath(__file__))
path = os.path.join(here, "mastercam_layout.tooldb")
if os.path.exists(path):
    os.remove(path)
db = sqlite3.connect(path)
db.execute("pragma page_size = 1024")
for sql in TABLES:
    db.execute(sql)

def guid(n):
    return hashlib.md5(("tool %d" % n).encode()).digest()

count = 0
def tool(name, number, dia, flute, shoulder, overall, shank, metric=True, description="", mill=True):
    """A tool: its row among the items, among the tools, and (for a mill's) among the mill tools."""
    global count
    count += 1
    g = guid(count)
    db.execute("insert into TlAssemblyItem (ID, Name, Description, IsMetric, Quantity) values (?, ?, ?, ?, 1)", (g, name, description, 1 if metric else 0))
    db.execute("insert into TlTool (ID, ToolNumber, ToolStation, IsCustom) values (?, ?, 0, 0)", (g, count))
    if mill:
        db.execute("insert into TlToolMill (ID, MCToolType, OverallLength, ShoulderLength, CuttingDepth, OverallDiameter, ArborDiameter, FluteCount, MfgToolCode) values (?, ?, ?, ?, ?, ?, ?, 2, ?)", (g, number, overall, shoulder, flute, dia, shank, "CODE-%d" % count))
    return g

def end(g, radius_type=0, corner=0.0, angle=180.0):
    db.execute("insert into TlToolEndmill (ID, TipDiameter, TaperAngle, TlRadiusType, CornerRadius, ChamferLength) values (?, 0, ?, ?, ?, 0)", (g, angle, radius_type, corner))

def drill(g, tip):
    db.execute("insert into TlToolDrill (ID, TipAngle, ShoulderAngle, CornerRadius) values (?, ?, 0, 0)", (g, tip))

db.execute("insert into _Header (id, version, DataVersion) values (?, 28, 0)", (guid(0),))

# ---- one of each type Mastercam numbers, in millimetres ----
drill(tool("CENTRE DRILL 3.15", 1, 8.0, 4.0, 10.0, 50.0, 8.0), 60.0)
drill(tool("SPOT DRILL 10 X 90", 2, 10.0, 5.0, 25.0, 70.0, 10.0), 90.0)
drill(tool("DRILL 6.8", 3, 6.8, 40.0, 45.0, 90.0, 6.8), 135.0)
tool("TAP M8 X 1.25", 4, 8.0, 20.0, 30.0, 90.0, 6.0)
tool("TAP M6 LH", 5, 6.0, 15.0, 25.0, 80.0, 4.5)
tool("REAMER 10 H7", 6, 10.0, 30.0, 40.0, 130.0, 10.0)
tool("BORING BAR 20", 7, 20.0, 10.0, 60.0, 120.0, 16.0)
tool("COUNTERBORE M8", 8, 15.0, 12.0, 30.0, 100.0, 12.0)
end(tool("COUNTERSINK 16 X 90", 9, 16.0, 8.0, 20.0, 60.0, 10.0), angle=90.0)
end(tool("END MILL 10 FLAT", 10, 10.0, 22.0, 30.0, 72.0, 10.0))
end(tool("END MILL 6 BALL", 11, 6.0, 12.0, 20.0, 57.0, 6.0), radius_type=3, corner=3.0)
end(tool("CHAMFER MILL 12 X 60", 12, 12.0, 6.0, 20.0, 70.0, 12.0), angle=60.0)
end(tool("FACE MILL 50", 13, 50.0, 10.0, 40.0, 60.0, 22.0))
end(tool("SLOT MILL 25 X 4", 14, 25.0, 4.0, 30.0, 80.0, 10.0))
end(tool("RADIUS MILL R2", 15, 10.0, 4.0, 20.0, 60.0, 10.0), radius_type=1, corner=2.0)
end(tool("DOVETAIL 20 X 60", 16, 20.0, 6.0, 25.0, 70.0, 10.0), angle=30.0)
end(tool("TAPER MILL 6 X 3 DEG", 17, 6.0, 20.0, 30.0, 75.0, 8.0), radius_type=1, corner=0.5, angle=3.0)
end(tool("LOLLIPOP 8", 18, 8.0, 6.0, 40.0, 80.0, 6.0), radius_type=3, corner=4.0)
end(tool("BULL NOSE 12 R1", 19, 12.0, 26.0, 36.0, 83.0, 12.0), radius_type=1, corner=1.0)
drill(tool("BLOCK DRILL 30", 20, 30.0, 60.0, 70.0, 150.0, 25.0), 180.0)
end(tool("ENGRAVER 6 X 60", 21, 6.0, 5.0, 15.0, 50.0, 6.0), angle=60.0)
drill(tool("BRAD POINT 8", 22, 8.0, 50.0, 55.0, 110.0, 8.0), 118.0)

# ---- a type with a number of no known meaning, told by the table that has more about it ----
g = tool("THREAD MILL M10 X 1.5", 30, 7.9, 15.0, 25.0, 64.0, 8.0)
db.execute("insert into TlToolThreading (ID, TipDiameter, TipAngle, TlRadiusType, CornerRadius, ThreadPitch, TlThreadShape, RootDiameter, ThreadAngle, NStarts) values (?, 0, 0, 0, 0, 1.5, 0, 0, 60, 1)", (g,))

# ---- filed as a flat end mill, with a corner radius: it is a bull nose ----
end(tool("END MILL 8 R0.5", 10, 8.0, 19.0, 25.0, 63.0, 8.0), radius_type=1, corner=0.5)
# ---- in inches: half an inch across, an inch and a quarter of flute ----
end(tool("1/2 FLAT 4FL", 10, 0.5, 1.25, 1.5, 3.0, 0.5, metric=False))
# ---- with a description too long for one page of the file ----
end(tool("END MILL 4 LONG NOTE", 10, 4.0, 11.0, 15.0, 50.0, 6.0, description="A note that goes on. " * 180))
# ---- with no name, which takes its maker's code ----
end(tool("", 10, 5.0, 13.0, 18.0, 57.0, 6.0))
# ---- with no diameter, which is left out ----
end(tool("NOTHING TO GO BY", 10, 0.0, 0.0, 0.0, 0.0, 0.0))
# ---- lathe tools, which are left out: a holder and an insert each ----
for name in ["OD ROUGH RIGHT 80 DEG", "OD GROOVE 3 WIDE"]:
    g = tool(name, 0, 0, 0, 0, 0, 0, mill=False)
    db.execute("insert into TlToolLathe (ID, ToolWidth, ToolHeight) values (?, 20, 20)", (g,))
# ---- and enough plain end mills that the tables are more than one level deep ----
for i in range(120):
    d = 1.0 + i * 0.25
    end(tool("END MILL %.2f FILLER" % d, 10, d, round(d * 2.5, 3), round(d * 3.0, 3), 60.0 + d, max(6.0, d)))

db.commit()
db.execute("vacuum")
db.close()
print(path, os.path.getsize(path), "bytes,", count, "tools")
