-module(collet_cli_ffi).
-export([plain_arguments/0]).

%% Arguments given after `gleam run` (or `erl ... -extra`), as UTF-8 binaries.
plain_arguments() ->
    [unicode:characters_to_binary(Arg) || Arg <- init:get_plain_arguments()].
