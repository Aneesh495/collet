-module(collet_http_ffi).
-export([serve/2]).

%% Minimal HTTP/1.1 listener (one request per connection) so the daemon can
%% expose the router without extra dependencies.
%% Handler is a Gleam fn(Method, Path, Body) -> {Status, ContentType, Body}.
serve(Port, Handler) ->
    Opts = [binary, {active, false}, {reuseaddr, true}, {packet, http_bin}, {backlog, 128}],
    case gen_tcp:listen(Port, Opts) of
        {ok, Listen} ->
            spawn_link(fun() -> accept_loop(Listen, Handler) end),
            {ok, nil};
        {error, Reason} ->
            {error, unicode:characters_to_binary(inet:format_error(Reason))}
    end.

accept_loop(Listen, Handler) ->
    case gen_tcp:accept(Listen) of
        {ok, Sock} ->
            Pid = spawn(fun() -> receive go -> handle(Sock, Handler) end end),
            gen_tcp:controlling_process(Sock, Pid),
            Pid ! go,
            accept_loop(Listen, Handler);
        {error, _} ->
            ok
    end.

handle(Sock, Handler) ->
    try
        case gen_tcp:recv(Sock, 0, 5000) of
            {ok, {http_request, Method, Uri, _Vsn}} ->
                Path = request_path(Uri),
                Len = read_headers(Sock, 0),
                ok = inet:setopts(Sock, [{packet, raw}]),
                Body = read_body(Sock, Len),
                {Status, CType, Out} = Handler(method_name(Method), Path, Body),
                send(Sock, Status, CType, Out);
            _ ->
                send(Sock, 400, <<"text/plain">>, <<"Bad Request">>)
        end
    catch _:_ ->
        catch send(Sock, 500, <<"text/plain">>, <<"Internal Server Error">>)
    end,
    gen_tcp:close(Sock).

method_name(M) when is_atom(M) -> atom_to_binary(M, utf8);
method_name(M) when is_binary(M) -> M.

request_path({abs_path, P}) -> strip_query(P);
request_path(_) -> <<"/">>.

strip_query(P) ->
    case binary:split(P, <<"?">>) of
        [Path | _] -> Path
    end.

read_headers(Sock, Len) ->
    case gen_tcp:recv(Sock, 0, 5000) of
        {ok, {http_header, _, 'Content-Length', _, V}} ->
            read_headers(Sock, binary_to_integer(V));
        {ok, {http_header, _, _, _, _}} ->
            read_headers(Sock, Len);
        {ok, http_eoh} ->
            Len
    end.

read_body(_Sock, 0) -> <<>>;
read_body(Sock, Len) when Len > 0, Len =< 1048576 ->
    case gen_tcp:recv(Sock, Len, 5000) of
        {ok, B} -> B;
        _ -> <<>>
    end.

send(Sock, Status, CType, Body) ->
    Reason = reason(Status),
    Head = [<<"HTTP/1.1 ">>, integer_to_binary(Status), <<" ">>, Reason,
            <<"\r\ncontent-type: ">>, CType,
            <<"\r\ncontent-length: ">>, integer_to_binary(byte_size(Body)),
            <<"\r\nconnection: close\r\n\r\n">>],
    gen_tcp:send(Sock, [Head, Body]).

reason(200) -> <<"OK">>;
reason(202) -> <<"Accepted">>;
reason(400) -> <<"Bad Request">>;
reason(404) -> <<"Not Found">>;
reason(_) -> <<"Status">>.
