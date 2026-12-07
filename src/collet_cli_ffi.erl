-module(collet_cli_ffi).
-export([plain_arguments/0, read_file/1, halt/1]).

%% Arguments given after `gleam run` (or `erl ... -extra`), as UTF-8 binaries.
plain_arguments() ->
    [unicode:characters_to_binary(Arg) || Arg <- init:get_plain_arguments()].

%% Reads a whole file; errors come back as a readable reason string.
read_file(Path) ->
    case file:read_file(Path) of
        {ok, Bin} -> {ok, Bin};
        {error, Reason} -> {error, unicode:characters_to_binary(file:format_error(Reason))}
    end.

%% Stops the VM with the given exit status once output is flushed.
halt(Status) ->
    erlang:halt(Status, [{flush, true}]).
