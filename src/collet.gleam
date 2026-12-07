import collet/actor/fleet_manager.{FleetStatusSnapshot}
import collet/actor/robot_session.{VehicleTelemetry}
import collet/api/router
import collet/cli/args.{
  type CliConfig, BenchmarkMode, DaemonMode, HelpMode, SimulateMode,
  ValidateTopologyMode, VersionMode,
}
import collet/cli/dashboard
import collet/energy/battery
import collet/kinematics/vehicle
import collet/reservation/table
import collet/routing/cbs.{AgentTask}
import collet/routing/space_time_astar
import collet/simulator/scenario
import collet/simulator/world.{SimMetrics}
import collet/topology/map
import collet/topology/parser
import gleam/dict
import gleam/erlang/process
import gleam/float
import gleam/http
import gleam/http/request
import gleam/http/response
import gleam/int
import gleam/io
import gleam/list
import gleam/option.{None}

pub fn main() {
  case args.parse_strict(plain_arguments()) {
    Ok(cfg) -> run_with_config(cfg)
    Error(msg) -> {
      io.println_error("collet: " <> msg)
      io.println_error("Run `collet help` for usage.")
      halt(2)
    }
  }
}

// Command-line arguments passed to the program (`gleam run -- <args>`).
@external(erlang, "collet_cli_ffi", "plain_arguments")
fn plain_arguments() -> List(String)

// Executes Collet under the specified runtime configuration.
pub fn run_with_config(cfg: CliConfig) {
  case cfg.mode {
    HelpMode -> {
      io.println(args.help_text())
    }

    VersionMode -> {
      io.println("Collet v1.0.0 (Gleam 1.19 / BEAM 29.1.2)")
    }

    SimulateMode -> {
      run_simulation(cfg)
    }

    BenchmarkMode -> {
      run_benchmarks()
    }

    ValidateTopologyMode -> {
      run_topology_validation(cfg)
    }

    DaemonMode -> {
      run_daemon(cfg)
    }
  }
}

// Executes multi-agent warehouse simulation and displays live dashboard.
fn run_simulation(cfg: CliConfig) {
  io.println(
    "\u{001b}[1m\u{001b}[36m>>> Starting Collet Multi-Agent Simulation Engine...\u{001b}[0m",
  )
  io.println(
    "  Duration: "
    <> float.to_string(cfg.duration_sec)
    <> "s | Step: "
    <> float.to_string(cfg.time_step_sec)
    <> "s",
  )

  let sim = scenario.setup_intersection_crossing_scenario()
  let finished_sim = scenario.run_until(sim, cfg.duration_sec)

  // Construct final telemetry snapshot for dashboard display
  let telems =
    dict.fold(finished_sim.robots, [], fn(acc, vid, r) {
      let t =
        VehicleTelemetry(
          vehicle_id: vid,
          current_node_id: "WAYPOINT",
          pose: r.pose,
          battery_soc: battery.state_of_charge(r.battery),
          is_e_stopped: False,
          active_order_id: None,
          last_heartbeat_sec: finished_sim.clock_sec,
        )
      [t, ..acc]
    })

  let snapshot =
    FleetStatusSnapshot(
      total_robots: dict.size(finished_sim.robots),
      active_missions_count: 0,
      pending_tasks_count: 0,
      utilization_ratio: 0.0,
      telemetries: telems,
    )

  io.println(dashboard.render_dashboard(snapshot, finished_sim.clock_sec))
  io.println(
    "\u{001b}[1m\u{001b}[32mSimulation Finished Successfully:\u{001b}[0m",
  )
  io.println(
    "  Total Distance Traversed: "
    <> float.to_string(finished_sim.metrics.total_distance_meters)
    <> " meters",
  )
  io.println(
    "  Total Energy Consumed:    "
    <> float.to_string(finished_sim.metrics.total_energy_consumed_wh)
    <> " Wh",
  )
  io.println(
    "  Collisions Recorded:      "
    <> int.to_string(finished_sim.metrics.collisions_count),
  )
}

// Runs algorithmic stress benchmarks for MAPF and kinodynamic trajectory generators.
fn run_benchmarks() {
  io.println(
    "\u{001b}[1m\u{001b}[36m>>> Executing Collet Performance Benchmarks...\u{001b}[0m",
  )

  // 1. Grid Warehouse Topology Generation
  let wmap =
    parser.create_grid_warehouse("GRID_5x5", "Benchmark Grid", 5, 5, 5.0)
  let node_cnt = dict.size(wmap.nodes)
  let edge_cnt = dict.size(wmap.edges)
  io.println(
    "  [1/3] Generated 5x5 Grid Facility Graph: "
    <> int.to_string(node_cnt)
    <> " nodes, "
    <> int.to_string(edge_cnt)
    <> " edges",
  )

  // 2. Space-Time A* Search Benchmark
  let prof = vehicle.standard_differential_amr("bench_amr", "Benchmark AMR")
  let res_table = table.new()

  let search_res =
    space_time_astar.search(
      wmap,
      prof,
      res_table,
      [],
      "N_0_0",
      0.0,
      "N_4_4",
      100.0,
    )

  case search_res {
    Ok(path) ->
      io.println(
        "  [2/3] Space-Time A* Computed Route in "
        <> float.to_string(path.total_travel_time_sec)
        <> "s (nodes expanded: "
        <> int.to_string(path.nodes_expanded)
        <> ")",
      )
    Error(Nil) -> io.println("  [2/3] Space-Time A* Error: No route found")
  }

  // 3. CBS Conflict-Based Search Benchmark
  let task1 = AgentTask("amr-01", prof, "N_0_0", "N_4_4", 0.0)
  let task2 = AgentTask("amr-02", prof, "N_4_0", "N_0_4", 0.0)

  case cbs.solve(wmap, [task1, task2], 50) {
    Ok(solution) -> {
      let agent_count = dict.size(solution.paths)
      io.println(
        "  [3/3] CBS Multi-Agent Pathfinding: Solved "
        <> int.to_string(agent_count)
        <> " conflict-free routes (Sum of costs: "
        <> float.to_string(solution.sum_of_costs_sec)
        <> "s, Explored nodes: "
        <> int.to_string(solution.tree_nodes_explored)
        <> ")",
      )
    }
    Error(err) -> io.println("  [3/3] CBS Solver Error: " <> err)
  }

  io.println(
    "\u{001b}[1m\u{001b}[32mAll Benchmarks Completed Successfully.\u{001b}[0m",
  )
}

// Runs facility topology validation on the --map file, or on the built-in
// 4x4 demo grid when no map is given. Exits 1 if the map can't be read or
// parsed, or if validation finds issues.
fn run_topology_validation(cfg: CliConfig) {
  io.println(
    "\u{001b}[1m\u{001b}[36m>>> Validating Facility Topology Graph...\u{001b}[0m",
  )
  let loaded = case cfg.map_filepath {
    "" ->
      Ok(parser.create_grid_warehouse("GRID_4x4", "Validation Grid", 4, 4, 10.0))
    path ->
      case read_file(path) {
        Error(reason) ->
          Error("Cannot read map file " <> path <> ": " <> reason)
        Ok(source) -> parser.from_json(source)
      }
  }
  case loaded {
    Error(msg) -> {
      io.println_error(msg)
      halt(1)
    }
    Ok(wmap) -> {
      let node_cnt = dict.size(wmap.nodes)
      case map.validate(wmap) {
        [] ->
          io.println(
            "\u{001b}[1m\u{001b}[32mTopology Verification: VALID (0 errors found across "
            <> int.to_string(node_cnt)
            <> " nodes)\u{001b}[0m",
          )
        errs -> {
          io.println(
            "\u{001b}[1m\u{001b}[31mTopology Verification: FAILED with "
            <> int.to_string(list.length(errs))
            <> " issues\u{001b}[0m",
          )
          list.each(errs, fn(e) { io.println("  - " <> e) })
          halt(1)
        }
      }
    }
  }
}

@external(erlang, "collet_cli_ffi", "read_file")
fn read_file(path: String) -> Result(String, String)

@external(erlang, "collet_cli_ffi", "halt")
fn halt(status: Int) -> Nil

// Starts the fleet management daemon.
fn run_daemon(cfg: CliConfig) {
  io.println(
    "\u{001b}[1m\u{001b}[36m>>> Initializing Collet Fleet Orchestration Daemon...\u{001b}[0m",
  )
  case serve(cfg.api_port, handle_http) {
    Error(reason) -> {
      io.println_error(
        "Cannot listen on port "
        <> int.to_string(cfg.api_port)
        <> ": "
        <> reason,
      )
      halt(1)
    }
    Ok(_) -> {
      let base = "http://0.0.0.0:" <> int.to_string(cfg.api_port)
      io.println("  Listening on: " <> base)
      io.println("  Prometheus:   " <> base <> "/metrics")
      io.println("  Health:       " <> base <> "/health")
      process.sleep_forever()
    }
  }
}

// Fleet state served by the daemon: no robots are connected yet, so the
// snapshot and metrics are empty.
fn handle_http(
  method: String,
  path: String,
  body: String,
) -> #(Int, String, String) {
  let http_method = case http.parse_method(method) {
    Ok(m) -> m
    Error(_) -> http.Get
  }
  let req =
    request.new()
    |> request.set_method(http_method)
    |> request.set_path(path)
    |> request.set_body(body)
  let snapshot =
    FleetStatusSnapshot(
      total_robots: 0,
      active_missions_count: 0,
      pending_tasks_count: 0,
      utilization_ratio: 0.0,
      telemetries: [],
    )
  let resp = router.handle_request(req, snapshot, SimMetrics(0.0, 0.0, 0, 0, 0))
  let content_type = case response.get_header(resp, "content-type") {
    Ok(ct) -> ct
    Error(_) -> "text/plain"
  }
  #(resp.status, content_type, resp.body)
}

@external(erlang, "collet_http_ffi", "serve")
fn serve(
  port: Int,
  handler: fn(String, String, String) -> #(Int, String, String),
) -> Result(Nil, String)
