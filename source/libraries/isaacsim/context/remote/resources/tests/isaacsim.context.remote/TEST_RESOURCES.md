module: isaacsim.context.remote

# Test Resources

This directory is the working directory for C++ tests of `isaacsim.context.remote`. The
`isaacsim::common::test::resolveResourcePath` C++ helper finds this file below the process working
directory.

- `keyless_goldens/context/`: replies of `isaacsim.server.simulation`, served through the host's
  `LocalContext`, to frozen requests without opt-in metadata, as an omniverse-simulation peer sends
  them; one file per scenario of `tests/cpp/ContextHostGoldens.cpp`.
  `keyless_goldens/context/frozen/` holds the replies of the cases that develop's tests compared
  with a server started without a context, recorded from develop's server with its context, one
  file per case; they normalize the path-dictionary ids of text attributes, each id on its own so
  that a row keeps its number of ids, and the order of the prims a HAS predicate lists, which vary
  between runs.
  To record them again, run the C++ tests with `ISAACSIM_RECORD_CONTEXT_GOLDENS` set to a
  directory and the `-ts='isaacsim.context.remote.context_goldens'` filter for the scenarios, or
  the `-ts='isaacsim.context.remote.plain_*,isaacsim.context.remote.peer_interop'` filter for the
  frozen cases, then copy the files, with their `frozen/` directory, into
  `keyless_goldens/context/`. Record only when the server's replies are meant to change, and
  re-record a frozen case only for a reply whose change is documented.

  The goldens keep develop's replies as they are, including two OVStage read defects: the authored
  `string label` of `/World/Box` reads as a path-dictionary id (`packed_uint64`), and `/World/Cube`
  `purpose` reads `geometry` instead of the schema fallback `default`. Lines carry no trailing
  whitespace; keep it that way when editing a fixture by hand.

- `facade_transcripts/`: what a stage-free and a simulating companion RemoteContext send for each
  write that goes through its joined simulation, and what the write returns: one file per kind of
  context, one case after another, each with its ordered requests in short and their reply codes,
  then the caller's result (code, message and details), from the cases of
  `tests/cpp/HostContextServer.cpp`'s "A context's writes through its joined simulation send the
  requests and return the results they did". They were recorded from the writes' path through the
  joined simulation's data API, so the writes keep their requests, refusals and refusal order when
  that path changes. Numbers are written in their shortest round-trip form, the same in every
  locale. To record them again, run the C++ tests with `ISAACSIM_RECORD_FACADE_TRANSCRIPTS` set to
  a directory and the `-ts='isaacsim.context.remote.facade_transcripts'` filter, then copy its
  `facade_transcripts/` here; record only for a documented change of those requests or results.
