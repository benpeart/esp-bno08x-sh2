# Vendored SH-2 library

| | |
|---|---|
| Source | https://github.com/ceva-dsp/sh2 |
| Version | v1.4.0 |
| Commit | b514b1e2586ddc195e553dac89fc94c637b25298 (2023-09-14) |
| License | Apache-2.0 (see the header of each file, and NOTICE.txt) |

All files are unmodified copies except `sh2.c`.

## Local changes

### sh2.c: default timeout for requests

Upstream, most requests (`getProdIdOp`, `getFrsOp`, `getCalConfigOp`, and
others) have `timeout_us == 0`, which `opProcess()` treats as "wait forever".
If the hub is disconnected or stops responding, the calling task never
returns. This copy waits at most `SH2_DEFAULT_OP_TIMEOUT_US` for those
requests and then fails with `SH2_ERR_TIMEOUT`, as it already does for
requests that have their own timeout. The component sets the value from
`CONFIG_BNO08X_SH2_OP_TIMEOUT_MS`.

### sh2.c: open a session without a reset

`sh2_open()` waits up to 200 ms for the "reset complete" message a hub sends
as it boots. `sh2_openNoReset()` opens the session the same way but without
that wait, for a hub the HAL did not reset (`bno08x_config_t.resume`, after
an ESP deep sleep). It is declared in `src/bno08x_sh2.c`, so `sh2.h` stays
unmodified.

## Updating

1. Copy the `.c` and `.h` files, `NOTICE.txt` and `README.md` from the new
   upstream release into this directory.
2. Reapply the changes above, or drop any that upstream has fixed.
3. Update the version and commit in this file and in the top-level NOTICE.
