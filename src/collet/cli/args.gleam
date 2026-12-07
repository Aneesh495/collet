import gleam/float
import gleam/int
import gleam/list
import gleam/result

// Operational mode chosen via command line invocation.
pub type CliMode {
  SimulateMode
  DaemonMode
  ValidateTopologyMode
  BenchmarkMode
  HelpMode
  VersionMode
}

// Configuration options parsed from command line arguments.
// An empty map_filepath means the built-in demo grid.
pub type CliConfig {
  CliConfig(
    mode: CliMode,
    map_filepath: String,
    fleet_size: Int,
    duration_sec: Float,
    time_step_sec: Float,
    api_port: Int,
    enable_cbs_solver: Bool,
  )
}

// Returns the default CLI runtime configuration.
pub fn default_config() -> CliConfig {
  CliConfig(
    mode: SimulateMode,
    map_filepath: "",
    fleet_size: 4,
    duration_sec: 60.0,
    time_step_sec: 0.1,
    api_port: 8080,
    enable_cbs_solver: True,
  )
}

// Parses a list of raw CLI string arguments into a typed CliConfig.
// Lenient: anything it does not understand is ignored.
pub fn parse(args: List(String)) -> CliConfig {
  case parse_flags(args, default_config(), False) {
    Ok(cfg) -> cfg
    Error(_) -> default_config()
  }
}

// Like `parse`, but reports unknown commands/options, options missing their
// value and unparsable numbers instead of silently dropping them.
pub fn parse_strict(args: List(String)) -> Result(CliConfig, String) {
  parse_flags(args, default_config(), True)
}

fn bad_value(strict: Bool, flag: String, value: String, fallback: a) {
  case strict {
    True -> Error("Invalid value for " <> flag <> ": " <> value)
    False -> Ok(fallback)
  }
}

fn parse_flags(
  args: List(String),
  cfg: CliConfig,
  strict: Bool,
) -> Result(CliConfig, String) {
  case args {
    [] -> Ok(cfg)
    ["--help", ..] | ["-h", ..] | ["help", ..] ->
      Ok(CliConfig(..cfg, mode: HelpMode))
    ["--version", ..] | ["-v", ..] | ["version", ..] ->
      Ok(CliConfig(..cfg, mode: VersionMode))
    ["sim", ..rest] ->
      parse_flags(rest, CliConfig(..cfg, mode: SimulateMode), strict)
    ["daemon", ..rest] ->
      parse_flags(rest, CliConfig(..cfg, mode: DaemonMode), strict)
    ["validate", ..rest] ->
      parse_flags(rest, CliConfig(..cfg, mode: ValidateTopologyMode), strict)
    ["benchmark", ..rest] ->
      parse_flags(rest, CliConfig(..cfg, mode: BenchmarkMode), strict)

    ["--map", path, ..rest] | ["-m", path, ..rest] ->
      parse_flags(rest, CliConfig(..cfg, map_filepath: path), strict)

    ["--fleet-size", size_str, ..rest] | ["-n", size_str, ..rest] -> {
      let size = case int.parse(size_str) {
        Ok(s) -> Ok(s)
        Error(_) -> bad_value(strict, "--fleet-size", size_str, cfg.fleet_size)
      }
      use s <- result.try(size)
      parse_flags(rest, CliConfig(..cfg, fleet_size: s), strict)
    }

    ["--duration", dur_str, ..rest] | ["-d", dur_str, ..rest] -> {
      let dur = case int.parse(dur_str) {
        Ok(d) -> Ok(int.to_float(d))
        Error(_) ->
          case float.parse(dur_str) {
            Ok(d) -> Ok(d)
            Error(_) ->
              bad_value(strict, "--duration", dur_str, cfg.duration_sec)
          }
      }
      use d <- result.try(dur)
      parse_flags(rest, CliConfig(..cfg, duration_sec: d), strict)
    }

    ["--port", port_str, ..rest] | ["-p", port_str, ..rest] -> {
      let p = case int.parse(port_str) {
        Ok(val) -> Ok(val)
        Error(_) -> bad_value(strict, "--port", port_str, cfg.api_port)
      }
      use p <- result.try(p)
      parse_flags(rest, CliConfig(..cfg, api_port: p), strict)
    }

    ["--no-cbs", ..rest] ->
      parse_flags(rest, CliConfig(..cfg, enable_cbs_solver: False), strict)

    [flag, ..rest] ->
      case strict {
        False -> parse_flags(rest, cfg, strict)
        True ->
          case rest {
            [] ->
              case is_value_flag(flag) {
                True -> Error("Missing value for " <> flag)
                False -> Error("Unknown argument: " <> flag)
              }
            _ -> Error("Unknown argument: " <> flag)
          }
      }
  }
}

fn is_value_flag(flag: String) -> Bool {
  list.contains(
    ["--map", "-m", "--fleet-size", "-n", "--duration", "-d", "--port", "-p"],
    flag,
  )
}

// Formats CLI help message text.
pub fn help_text() -> String {
  "Collet: Autonomous Mobile Robot & AGV Fleet Orchestration Platform

USAGE:
    collet <COMMAND> [OPTIONS]

COMMANDS:
    sim         Execute multi-agent warehouse simulation
    daemon      Start production BEAM fleet coordinator & REST/Prometheus API
    validate    Perform topology sanity validation on facility JSON map
    benchmark   Run kinodynamic trajectory and CBS solver stress benchmarks
    help        Display this help information
    version     Display version information

OPTIONS:
    -m, --map <PATH>          Facility topology JSON (validate; default: built-in 4x4 grid)
    -n, --fleet-size <INT>    Number of concurrent AMRs (default: 4)
    -d, --duration <SEC>      Simulation duration in seconds (default: 60)
    -p, --port <INT>          HTTP REST and Prometheus metrics port (default: 8080)
        --no-cbs              Disable high-order CBS solver; fall back to Space-Time A*
"
}
