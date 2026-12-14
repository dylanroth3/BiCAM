//! A fixture read from a model file: its true shape, to draw and to keep the tool out of.
//!
//! The model is kept as it was read. Where it stands on a job is the box of the
//! [`Clamp`](super::Clamp) that carries it: the model's own box, turned a quarter turn at a time
//! about Z. So everything that knows a holding device only as a box still has one to go by. What
//! the shape adds is its heights seen from above: how low a cutter may come at any spot.
//!
//! Seen from above is all it is: under an overhang the fixture counts as solid.

use super::mesh::{self, Cutter, HeightMap, Mesh};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::sync::Arc;

/// The kinds of file a fixture is read from (lower case, no dot).
pub const FORMATS: &[&str] = &["step", "stp", "stl", "obj"];

/// How fine the heights are kept, mm: finer than this only if the fixture is small, coarser only
/// if it is over 400 mm long.
const CELL: f64 = 0.5;

/// The most places one fixture holds the same part at.
pub const MOST_STATIONS: usize = 64;

/// The shape of a fixture.
#[derive(Clone)]
pub struct Solid {
    /// The model as the file gave it, millimetres.
    pub mesh: Arc<Mesh>,
    /// Its heights seen from above, in the model's own coordinates. Where the model is not, there is nothing.
    map: Arc<HeightMap>,
    /// The model's own box.
    lo: [f64; 3],
    hi: [f64; 3],
    /// Quarter turns about Z, anticlockwise seen from above.
    pub turn: u8,
    /// The file it was read from, by name: to say what it is.
    pub file: String,
    /// The work zero, where it is the fixture's own: a point of the model, in the model's own coordinates.
    /// It goes wherever the fixture goes. (Whether X0 Y0, Z0 or both are taken from it is for the job to say.)
    pub zero: Option<[f64; 3]>,
    /// More places on it where the same part is held: how far each is from the first, across, in the
    /// model's own coordinates. The first is where the job's zero is, and is not in this list.
    pub stations: Vec<[f64; 2]>,
    /// What stands for the model where two are compared, or one is kept by name.
    key: u64,
}

impl std::fmt::Debug for Solid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // (never the triangles: this is printed to tell one state of a job from another)
        write!(f, "Solid({:016x}, turn {}, {:?}, zero {:?}, stations {:?})", self.key, self.turn, self.file, self.zero, self.stations)
    }
}

impl PartialEq for Solid {
    fn eq(&self, other: &Self) -> bool {
        self.key == other.key && self.turn == other.turn && self.file == other.file && self.zero == other.zero && self.stations == other.stations
    }
}

#[derive(Serialize)]
struct Written<'a> {
    file: &'a str,
    turn: u8,
    #[serde(skip_serializing_if = "Option::is_none")]
    zero: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    stations: &'a [[f64; 2]],
    tris: &'a Vec<[[f32; 3]; 3]>,
}

#[derive(Deserialize)]
struct Read {
    #[serde(default)]
    file: String,
    #[serde(default)]
    turn: u8,
    #[serde(default)]
    zero: Option<[f64; 3]>,
    #[serde(default)]
    stations: Vec<[f64; 2]>,
    #[serde(default)]
    tris: Vec<[[f32; 3]; 3]>,
}

impl Serialize for Solid {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        Written { file: &self.file, turn: self.turn, zero: self.zero, stations: &self.stations, tris: &self.mesh.tris }.serialize(s)
    }
}

/// A fixture's shape out of a job file. One that cannot be used (no triangles, broken numbers) is
/// let go of without failing the whole job: the fixture is then the box it stands in.
pub fn lenient<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Solid>, D::Error> {
    let read: Option<Read> = Option::deserialize(d)?;
    Ok(read.and_then(|r| {
        let mut solid = Solid::new(Mesh { tris: r.tris, face: Vec::new() }, &r.file).ok()?;
        solid.turn = r.turn % 4;
        solid.zero = r.zero.filter(|z| z.iter().all(|v| v.is_finite()));
        solid.stations = r.stations.into_iter().filter(|s| s.iter().all(|v| v.is_finite())).take(MOST_STATIONS - 1).collect();
        Some(solid)
    }))
}

impl Solid {
    /// The shape of a model, as it was read.
    pub fn new(mesh: Mesh, file: &str) -> Result<Solid, String> {
        if mesh.tris.is_empty() {
            return Err("The model has no triangles".into());
        }
        if mesh.tris.iter().flatten().flatten().any(|v| !v.is_finite()) {
            return Err("The model has broken coordinates".into());
        }
        if mesh.tris.iter().flatten().flatten().any(|v| v.abs() as f64 > super::FURTHEST) {
            return Err("The model reaches over 100 m from its origin, which is out of all reason: the file is damaged, or in the wrong unit".into());
        }
        let (lo, hi) = mesh.bounds().ok_or("The model has no triangles")?;
        let span = (hi[0] - lo[0]).max(hi[1] - lo[1]);
        if span < 1e-6 {
            return Err("The model has no size seen from above: there is nothing to stand the stock on".into());
        }
        let cells = ((span + 2.0) / CELL).ceil().clamp(200.0, 800.0) as usize;
        let mut map = HeightMap::new(&mesh, cells, 1.0).ok_or("The model has no triangles")?;
        // where the model is not, there is nothing to run into, however low the tool goes
        map.floor = f32::NEG_INFINITY;
        // The heights are taken at the middle of each cell, which a rib thinner than a cell can slip
        // between. Every edge of the model is marked as well, so nothing that stands up is missed.
        let (cell, nx, ny, origin) = (map.cell, map.nx, map.ny, map.origin);
        let mut mark = |x: f64, y: f64, z: f32| {
            let (i, j) = (((x - origin[0]) / cell).floor(), ((y - origin[1]) / cell).floor());
            if i >= 0.0 && j >= 0.0 && (i as usize) < nx && (j as usize) < ny {
                let k = j as usize * nx + i as usize;
                if z > map.z[k] {
                    map.z[k] = z;
                }
            }
        };
        for t in &mesh.tris {
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                let len = (((b[0] - a[0]) as f64).powi(2) + ((b[1] - a[1]) as f64).powi(2)).sqrt();
                let steps = ((len / (cell * 0.5)).ceil() as usize).clamp(1, 20_000);
                for s in 0..=steps {
                    let f = s as f32 / steps as f32;
                    mark((a[0] + (b[0] - a[0]) * f) as f64, (a[1] + (b[1] - a[1]) * f) as f64, a[2] + (b[2] - a[2]) * f);
                }
            }
        }
        // (the same model gives the same key wherever and whenever it is read: files are kept by it)
        let mut key: u64 = 0xcbf2_9ce4_8422_2325;
        for v in mesh.tris.iter().flatten().flatten() {
            for byte in v.to_bits().to_le_bytes() {
                key = (key ^ byte as u64).wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
        Ok(Solid { mesh: Arc::new(mesh), map: Arc::new(map), lo, hi, turn: 0, file: file.to_string(), zero: None, stations: Vec::new(), key })
    }

    /// Read a fixture from a model file by its extension (lower case, no dot).
    pub fn read(ext: &str, bytes: &[u8], file: &str) -> Result<Solid, String> {
        let mesh = match ext {
            "step" | "stp" => super::step::load(&String::from_utf8_lossy(bytes))?.mesh,
            "stl" | "obj" => {
                let mut mesh = mesh::load(ext, bytes)?;
                mesh.repair();
                mesh
            }
            other => return Err(format!("Files ending in .{} are not a 3D model format BiCAM reads. A fixture is read from STEP, STL or OBJ", other)),
        };
        Solid::new(mesh, file)
    }

    /// A model the library kept, read back exactly as it was written.
    pub fn kept(bytes: &[u8], file: &str) -> Result<Solid, String> {
        Solid::new(mesh::stl(bytes)?, file)
    }

    /// The model as a binary STL file: what the library keeps of it.
    pub fn stl(&self) -> Vec<u8> {
        let mut out = vec![0u8; 80];
        out[..13].copy_from_slice(b"BiCAM fixture");
        out.extend((self.mesh.tris.len() as u32).to_le_bytes());
        for t in &self.mesh.tris {
            out.extend([0u8; 12]);
            for p in t {
                for v in p {
                    out.extend(v.to_le_bytes());
                }
            }
            out.extend([0u8; 2]);
        }
        out
    }

    /// The name its model is kept under in the library's folder.
    pub fn kept_as(&self) -> String {
        format!("{:016x}.stl", self.key)
    }

    pub fn triangles(&self) -> usize {
        self.mesh.tris.len()
    }

    /// How fine its heights are kept, mm.
    pub fn cell(&self) -> f64 {
        self.map.cell
    }

    /// The model's box turned as the fixture is: its least and greatest corner, about the model's own origin.
    fn turned(&self) -> ([f64; 3], [f64; 3]) {
        let (lo, hi) = (self.lo, self.hi);
        match self.turn % 4 {
            1 => ([-hi[1], lo[0], lo[2]], [-lo[1], hi[0], hi[2]]),
            2 => ([-hi[0], -hi[1], lo[2]], [-lo[0], -lo[1], hi[2]]),
            3 => ([lo[1], -hi[0], lo[2]], [hi[1], -lo[0], hi[2]]),
            _ => (lo, hi),
        }
    }

    /// How wide, deep and tall it is, turned as it is.
    pub fn size(&self) -> [f64; 3] {
        let (lo, hi) = self.turned();
        [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]]
    }

    /// A point of the model, turned as the fixture is: about the model's own origin.
    fn turn_point(&self, p: [f64; 3]) -> [f64; 3] {
        match self.turn % 4 {
            1 => [-p[1], p[0], p[2]],
            2 => [-p[0], -p[1], p[2]],
            3 => [p[1], -p[0], p[2]],
            _ => p,
        }
    }

    /// How far each station after the first is from the first, across, as the fixture now stands.
    pub fn stations_across(&self) -> Vec<[f64; 2]> {
        self.stations.iter().map(|s| {
            let t = self.turn_point([s[0], s[1], 0.0]);
            [t[0], t[1]]
        }).collect()
    }

    /// Set the stations after the first from how far each is from the first, across, as the fixture now stands.
    pub fn set_stations_across(&mut self, across: &[[f64; 2]]) {
        // (a quarter turn the other way: three more the same way)
        let back = Solid { turn: (4 - self.turn % 4) % 4, stations: Vec::new(), ..self.clone() };
        self.stations = across.iter().filter(|s| s.iter().all(|v| v.is_finite())).take(MOST_STATIONS - 1).map(|s| {
            let t = back.turn_point([s[0], s[1], 0.0]);
            [t[0], t[1]]
        }).collect();
    }

    /// Where its zero is from the least corner of its box, turned as it is: across, and up from its underside.
    pub fn zero_from_corner(&self) -> Option<[f64; 3]> {
        let (z, (lo, _)) = (self.turn_point(self.zero?), self.turned());
        Some([z[0] - lo[0], z[1] - lo[1], z[2] - lo[2]])
    }

    /// The fixture standing with the least corner of its box at `corner`.
    pub fn at(&self, corner: [f64; 3]) -> Placed<'_> {
        let (lo, _) = self.turned();
        Placed { solid: self, shift: [corner[0] - lo[0], corner[1] - lo[1], corner[2] - lo[2]] }
    }
}

/// A fixture where it stands on a job.
pub struct Placed<'a> {
    solid: &'a Solid,
    /// What is added to a point of the model, once turned, to put it on the job.
    shift: [f64; 3],
}

impl Placed<'_> {
    /// A point on the job, in the model's own coordinates (across only).
    fn own(&self, x: f64, y: f64) -> [f64; 2] {
        let (x, y) = (x - self.shift[0], y - self.shift[1]);
        match self.solid.turn % 4 {
            1 => [y, -x],
            2 => [-x, -y],
            3 => [-y, x],
            _ => [x, y],
        }
    }

    /// A point on the job, in the model's own coordinates.
    pub fn own3(&self, q: [f64; 3]) -> [f64; 3] {
        let p = self.own(q[0], q[1]);
        [p[0], p[1], q[2] - self.shift[2]]
    }

    /// Where the fixture's zero is on the job, if it has one.
    pub fn zero(&self) -> Option<[f64; 3]> {
        let z = self.solid.turn_point(self.solid.zero?);
        Some([z[0] + self.shift[0], z[1] + self.shift[1], z[2] + self.shift[2]])
    }

    /// How low the tip of a round cutter of radius `r`, flat underneath, can come at (x, y) before it
    /// meets the fixture. Nothing under it at all: as low as you like.
    pub fn floor(&self, x: f64, y: f64, r: f64) -> f64 {
        let p = self.own(x, y);
        self.solid.map.drop_cutter(p[0], p[1], &Cutter { radius: r.max(0.0), corner: 0.0, taper: 0.0 }) + self.shift[2]
    }

    /// The highest the fixture stands anywhere over a rectangle of the job, or `None` if no part of
    /// it is there.
    pub fn top_over(&self, lo: [f64; 2], hi: [f64; 2]) -> Option<f64> {
        if hi[0] <= lo[0] || hi[1] <= lo[1] {
            return None;
        }
        let (a, b) = (self.own(lo[0], lo[1]), self.own(hi[0], hi[1]));
        let (lo, hi) = ([a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])]);
        let map = &self.solid.map;
        let cell = |v: f64, origin: f64, n: usize| (((v - origin) / map.cell).floor().max(0.0) as usize).min(n.saturating_sub(1));
        if hi[0] < map.origin[0] || hi[1] < map.origin[1] || lo[0] > map.origin[0] + map.nx as f64 * map.cell || lo[1] > map.origin[1] + map.ny as f64 * map.cell {
            return None;
        }
        let mut best = f32::NEG_INFINITY;
        for j in cell(lo[1], map.origin[1], map.ny)..=cell(hi[1], map.origin[1], map.ny) {
            for i in cell(lo[0], map.origin[0], map.nx)..=cell(hi[0], map.origin[0], map.nx) {
                best = best.max(map.z[j * map.nx + i]);
            }
        }
        (best > f32::NEG_INFINITY).then(|| best as f64 + self.shift[2])
    }

    /// The model's triangles where the fixture stands: to draw.
    pub fn mesh(&self) -> Mesh {
        let (c, s) = match self.solid.turn % 4 {
            1 => (0.0, 1.0),
            2 => (-1.0, 0.0),
            3 => (0.0, -1.0),
            _ => (1.0, 0.0),
        };
        Mesh { tris: self.solid.mesh.transformed([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], self.shift).tris, face: Vec::new() }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A box as twelve triangles.
    pub fn block(lo: [f32; 3], hi: [f32; 3]) -> Vec<[[f32; 3]; 3]> {
        let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
        [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
    }

    /// A plate 100 x 60 x 10 with a rail 10 wide and 15 taller along its left side: its own origin
    /// at the plate's front left corner, underneath.
    pub fn railed() -> Solid {
        let mut tris = block([0.0, 0.0, 0.0], [100.0, 60.0, 10.0]);
        tris.extend(block([0.0, 0.0, 10.0], [10.0, 60.0, 25.0]));
        Solid::new(Mesh { tris, face: Vec::new() }, "railed.stl").unwrap()
    }

    #[test]
    fn a_cutter_comes_down_to_the_fixture_where_it_is_and_past_it_where_it_is_not() {
        let solid = railed();
        assert_eq!(solid.size(), [100.0, 60.0, 25.0]);
        // standing with its corner at X200 Y100, its underside at Z-40
        let at = solid.at([200.0, 100.0, -40.0]);
        // over the plate: down to its top face; over the rail: to the rail's
        assert!((at.floor(260.0, 130.0, 3.0) - -30.0).abs() < 1e-4, "{}", at.floor(260.0, 130.0, 3.0));
        assert!((at.floor(205.0, 130.0, 3.0) - -15.0).abs() < 1e-4);
        // a cutter beside the rail, clear of it by more than the heights are fine: the plate only
        assert!((at.floor(210.0 + 3.0 + 2.0 * solid.cell(), 130.0, 3.0) - -30.0).abs() < 1e-4);
        // and one that overlaps it: kept up on the rail
        assert!((at.floor(212.0, 130.0, 3.0) - -15.0).abs() < 1e-4);
        // off the fixture altogether there is nothing to meet
        assert_eq!(at.floor(150.0, 130.0, 3.0), f64::NEG_INFINITY);
        assert_eq!(at.floor(260.0, 300.0, 3.0), f64::NEG_INFINITY);
        // the highest it stands over a patch: plate, rail, nothing
        assert!((at.top_over([240.0, 110.0], [280.0, 150.0]).unwrap() - -30.0).abs() < 1e-4);
        assert!((at.top_over([202.0, 110.0], [280.0, 150.0]).unwrap() - -15.0).abs() < 1e-4);
        assert_eq!(at.top_over([0.0, 0.0], [50.0, 50.0]), None);
    }

    #[test]
    fn a_fixture_turns_a_quarter_at_a_time_within_its_box() {
        let mut solid = railed();
        // a quarter turn anticlockwise: the rail that was along the left is now along the front
        solid.turn = 1;
        assert_eq!(solid.size(), [60.0, 100.0, 25.0]);
        let at = solid.at([0.0, 0.0, 0.0]);
        assert!((at.floor(30.0, 5.0, 1.0) - 25.0).abs() < 1e-4);
        assert!((at.floor(30.0, 50.0, 1.0) - 10.0).abs() < 1e-4);
        // half a turn: along the right
        solid.turn = 2;
        assert_eq!(solid.size(), [100.0, 60.0, 25.0]);
        let at = solid.at([0.0, 0.0, 0.0]);
        assert!((at.floor(95.0, 30.0, 1.0) - 25.0).abs() < 1e-4);
        assert!((at.floor(50.0, 30.0, 1.0) - 10.0).abs() < 1e-4);
        // three quarters: along the back
        solid.turn = 3;
        let at = solid.at([0.0, 0.0, 0.0]);
        assert!((at.floor(30.0, 95.0, 1.0) - 25.0).abs() < 1e-4);
        assert!((at.floor(30.0, 50.0, 1.0) - 10.0).abs() < 1e-4);
        // and what is drawn stands in the same box as what is checked
        let (lo, hi) = at.mesh().bounds().unwrap();
        assert!((lo[0]).abs() < 1e-4 && (lo[1]).abs() < 1e-4 && (hi[0] - 60.0).abs() < 1e-4 && (hi[1] - 100.0).abs() < 1e-4, "{:?} {:?}", lo, hi);
        let drawn_rail = at.mesh().tris.iter().flatten().filter(|p| p[2] > 20.0).map(|p| p[1]).fold(f32::MAX, f32::min);
        assert!((drawn_rail - 90.0).abs() < 1e-3, "{}", drawn_rail);
    }

    #[test]
    fn a_zero_on_a_fixture_goes_with_it_however_it_is_turned() {
        let mut solid = railed();
        // put on a point of the job, it is kept as a point of the model: here the top of the rail's front right corner
        let at = solid.at([200.0, 100.0, -40.0]);
        let own = at.own3([210.0, 100.0, -15.0]);
        assert!((own[0] - 10.0).abs() < 1e-9 && own[1].abs() < 1e-9 && (own[2] - 25.0).abs() < 1e-9, "{:?}", own);
        solid.zero = Some(own);
        assert_eq!(solid.at([200.0, 100.0, -40.0]).zero(), Some([210.0, 100.0, -15.0]));
        assert_eq!(solid.zero_from_corner(), Some([10.0, 0.0, 25.0]));
        // moved, it is as far from the fixture's corner as before
        assert_eq!(solid.at([0.0, 0.0, 0.0]).zero(), Some([10.0, 0.0, 25.0]));
        // turned a quarter turn the rail is along the front, and the zero is still on that corner of it
        solid.turn = 1;
        let at = solid.at([0.0, 0.0, 0.0]);
        let z = at.zero().unwrap();
        assert!((z[0] - 60.0).abs() < 1e-9 && (z[1] - 10.0).abs() < 1e-9 && (z[2] - 25.0).abs() < 1e-9, "{:?}", z);
        assert!((at.floor(z[0] - 2.0, z[1] - 2.0, 0.5) - 25.0).abs() < 1e-4 && (at.floor(z[0] - 2.0, z[1] + 3.0, 0.5) - 10.0).abs() < 1e-4);
        // and the way back from the job to the model is the same point
        let back = at.own3(z);
        assert!((0..3).all(|k| (back[k] - own[k]).abs() < 1e-9), "{:?}", back);
        // it is written with the fixture and read back with it
        #[derive(Serialize, Deserialize)]
        struct Holder {
            #[serde(default, deserialize_with = "lenient")]
            shape: Option<Solid>,
        }
        let read: Holder = serde_json::from_str(&serde_json::to_string(&Holder { shape: Some(solid.clone()) }).unwrap()).unwrap();
        assert_eq!(read.shape.unwrap().zero, Some(own));
    }

    #[test]
    fn a_rib_thinner_than_the_heights_are_kept_is_still_seen() {
        // a plate with a rib 0.1 mm thick standing 20 mm up from it, placed to fall between the middles of the cells
        let mut tris = block([0.0, 0.0, 0.0], [100.0, 60.0, 5.0]);
        tris.extend(block([40.02, 0.0, 5.0], [40.12, 60.0, 25.0]));
        let solid = Solid::new(Mesh { tris, face: Vec::new() }, "rib.stl").unwrap();
        let at = solid.at([0.0, 0.0, 0.0]);
        for y in [1.0, 17.3, 30.0, 59.0] {
            assert!((at.floor(40.07, y, 0.5) - 25.0).abs() < 1e-4, "at Y{}: {}", y, at.floor(40.07, y, 0.5));
        }
    }

    #[test]
    fn a_fixture_is_the_same_out_of_a_file_as_it_went_in() {
        let mut solid = railed();
        solid.turn = 3;
        // the model it keeps in the library reads back as the same model
        let back = Solid::kept(&solid.stl(), "railed.stl").unwrap();
        assert_eq!(back.kept_as(), solid.kept_as());
        assert_eq!(back.triangles(), 24);
        // and in a job file it keeps its turn and its name
        #[derive(Serialize, Deserialize)]
        struct Holder {
            #[serde(default, deserialize_with = "lenient")]
            shape: Option<Solid>,
        }
        let text = serde_json::to_string(&Holder { shape: Some(solid.clone()) }).unwrap();
        let read: Holder = serde_json::from_str(&text).unwrap();
        assert_eq!(read.shape.as_ref(), Some(&solid));
        assert_eq!(read.shape.unwrap().at([0.0; 3]).floor(30.0, 95.0, 1.0), solid.at([0.0; 3]).floor(30.0, 95.0, 1.0));
        // one with nothing in it is let go of, and the rest of the file is still read
        let read: Holder = serde_json::from_str(r#"{"shape":{"file":"x.stl","turn":0,"tris":[]}}"#).unwrap();
        assert!(read.shape.is_none());
    }

    #[test]
    fn a_file_that_is_not_a_model_is_refused_and_says_why() {
        assert_eq!(Solid::read("stl", b"this is not a model at all", "bad.stl").unwrap_err(), "This is not an STL file");
        assert_eq!(Solid::read("step", b"nor is this", "bad.step").unwrap_err(), "This is not a STEP file");
        assert!(Solid::read("dxf", b"0\nSECTION", "plate.dxf").unwrap_err().contains("STEP, STL or OBJ"));
        // an STL with no triangles in it
        assert_eq!(Solid::read("stl", b"solid nothing\nendsolid nothing\n", "empty.stl").unwrap_err(), "The model has no triangles");
        // a flat line of a model, with no size seen from above
        let line = Mesh { tris: vec![[[0.0, 0.0, 0.0], [0.0, 0.0, 5.0], [0.0, 0.0, 9.0]]], face: Vec::new() };
        assert!(Solid::new(line, "line.stl").unwrap_err().contains("no size seen from above"));
    }
}
