//! Compile the existing coordinator and its mod planner verbatim. Only the
//! external I/O and time sources are replaced in this simulator executable.
#[allow(dead_code)]
mod ports;
mod runtime;

#[allow(
    unused_imports,
    unused_assignments,
    unused_variables,
    unused_mut,
    dead_code
)]
mod sut {
    use crate::ports::{crossterm, socketcan, zmq};
    use crate::runtime::platform as std;

    // Keep the terminal UI out of the JSON pipe. Observe the real status
    // messages at their normal cadence rather than inferring mode from RPM.
    macro_rules! print {
        ($($arg:tt)*) => { crate::runtime::observe(&format!($($arg)*)) };
    }
    macro_rules! println {
        ($($arg:tt)*) => {
            ()
        };
    }

    include!("../../../UMRS/src/main.rs");

    pub fn run() {
        main();
    }

    #[test]
    fn planner_routes_around_barrier_and_rejects_sealed_map() {
        let mut grid = [[0u8; 300]; 300];
        grid[40][0..51].fill(80);
        let route = planner::find_manhattan_path(&grid, 30, 30, 50, 30).unwrap();
        assert_eq!(route.first(), Some(&(30, 30)));
        assert_eq!(route.last(), Some(&(50, 30)));
        assert!(route.iter().any(|(_, z)| *z >= 56));
        grid[40].fill(80);
        assert!(planner::find_manhattan_path(&grid, 30, 30, 50, 30).is_none());
    }
}

fn main() {
    sut::run();
}
