# SDO block download: a sub-block accepted twice (abort `0x06070012` at the block end)

Status: fixed in esphome/esphome#23830 (open, 2026-12-05): first fix option 1, narrowed after review to fix option 2
(only the sub-block timeout is lengthened by the pass's `CO_process()` time, `2c77910e50`; `canopen-full`
`bb441bc4f7`; house nodes via mrk-its/esphome `canopen-house-fix` `c69e3ee896`, dimmer4 since 2026-12-05), confirmed on
dimmer4 2026-12-04 (below). Seen twice, on dimmer4, during a hub OTA (CiA 302-3,
[canopen_ota.md](../canopen_ota.md), "In use"). Affects any SDO block download to a hub node, not only OTA.

## What happened

2026-11-29 11:27-11:29, can2mqtt 0.2.13-b7 (add-on), dimmer4 (node 55 = `0x37`, ESP32-S3, hub copy synced from
`canopen-full` `d9fdfe9e41`), firmware `2026.12.0.20261129.112712`, 320,256 bytes, block size 16:

```
11:27:33 canopen.sdo.client INFO Initiating block download for 0x1F50:01
11:27:33 canopen.sdo.client INFO Expected size of data is 320256 bytes
11:27:33 canopen.sdo.client INFO Server requested a block size of 16
11:29:13 canopen.sdo.client INFO sent 320256 of 320256 bytes (100.0%)
11:29:13 canopen.sdo.client INFO Ending block transfer...
11:29:13 can2mqtt.entities  ERROR firmware update error: download aborted: Code 0x06070012, Data type does not match,
         length of service parameter too high, flash status 0x00000001 (error 0, backend 0x00)
```

The abort is the server's reply to the client's block end request (`BlockDownloadStream.close()` ->
`request_response()`). Flash status `0x00000001`: download in progress, no error: `ProgramDownload` never saw the end of
the transfer, the abort came from CANopenNode. can2mqtt reloaded the node; the retry at 11:30:12 (stop, clear, the same
image) went through in 98.3 s, CRC-32 verified, image started. The other eight CiA 302-3 uploads that day (all five
dimmers) had no error.

Retransmissions: can2mqtt (canopen-asyncio) logs `sent N of M bytes` only for sub-blocks acknowledged in full, not after
a retransmission (`_block_ack()` returns from `_retransmit()` before `progress()`). The failed run logged 2,826 of
those lines, its retry 2,856, for about 2,860 sub-blocks (320,256 / 112): roughly 30 retransmissions in the failed run,
3-4 in the retry. The node was losing frames (or timing out sub-blocks) far more often in the failed run.

No remote logs from dimmer4 in that window (can2mqtt only had `node.dimmer2` and `node.stm32l4-biuro-switch` lines).

**Second time, 2026-12-04 21:47-21:49** (can2mqtt add-on, same dimmer4 firmware `20261129.112712` receiving, so the
same hub code): installing the PR 8 test build (301,648 bytes, block size 16), the same abort at the block end, flash
status `0x00000001`; the retry with the same image went through (93.8 s). Both runs logged 2,672 progress lines for
2,694 sub-blocks (about 22 retransmissions each), so this time the failed run had no more frame loss than its retry:
fits a single stall, not lossy frames. Two uploads later (the PR 8 build receiving, one of them cut at 30% by an add-on
restart) went through. 2 failures in the 12 CiA 302-3 uploads to the dimmers so far.

**Confirmed on dimmer4, 2026-12-04 22:27-23:12** (test builds of the PR 8 tree with a patched hub copy in
`~/.cache/pr8-build/repro2`: `CANopenOTAComponent::backend_write()` sleeps 800 ms on the 1000th write of the first
download after boot, WARN diagnostics around `CO_process()`): 4 of 4 first attempts without the fix failed (CRC error
`0x05040004`, received size equal to the indicated one), each with exactly one sub-block timeout right after the stall
(`slow pass: dt 818 ms` -> `sub-block timeout: timer 0 ms + dt 818 ms`), then a run of short acks (2, 4/5, 8, 11, 14/16
over several sub-blocks: the client one acknowledgement behind, resending the wrong segments); every retry (no stall)
passed. With fix option 1 (`last_us_` taken after `CO_process()`, `-DREPRO_FIX`), 3 of 3 first attempts with the same
stall passed (their node logs are lost to the reboot). The real 64 KiB erases show as 100-112 ms passes; a 150 ms
sub-block timeout (no forced stall) gave 0 failures in 6 uploads. The end isn't always `0x06070012`: the client being
one ack behind can also even out the count and break only the CRC.

## Where the abort comes from

CANopenNode `301/CO_SDOserver.c` (4.1.0-esphome.3), `CO_SDO_ST_DOWNLOAD_BLK_END_REQ` -> `validateAndWriteToOD()`:

```c
if (SDO->finished) {
    /* Verify if size of data downloaded matches size indicated. */
    if ((SDO->sizeInd > 0U) && (SDO->sizeTran != SDO->sizeInd)) {
        *abortCode = (SDO->sizeTran > SDO->sizeInd) ? CO_SDO_AB_DATA_LONG : CO_SDO_AB_DATA_SHORT;
```

So the server counted more bytes (`sizeTran`) than the client indicated (`sizeInd` = 320,256), before the last buffer
went to the OD (hence flash status still "in progress"). `sizeTran` grows only in `CO_SDO_receive()`, by 7 per segment
accepted in sequence (`seqno == block_seqno + 1`). More bytes than sent means some segments were accepted twice.

## Likely mechanism: a sub-block timeout right after the acknowledgement

The pieces:

- **Sub-block timeout.** In `CO_SDO_ST_DOWNLOAD_BLK_SUBBLOCK_REQ` the server adds `timeDifference_us` to
  `block_timeoutTimer`; at `block_SDOtimeoutTime_us` (= 0.7 x the SDO server timeout) it goes to
  `CO_SDO_ST_DOWNLOAD_BLK_SUBBLOCK_RSP`: it acknowledges the segments it has (`0xA2`, ackseq = `block_seqno`), sets
  `block_seqno = 0` and expects a new sub-block starting at seqno 1. The hub passes 1000 ms as the SDO server timeout to
  `CO_CANopenInit()` (`canopen.cpp`), so the sub-block timeout is **700 ms**.
- **The timer starts when the acknowledgement is queued, not sent.** `CO_SDO_ST_DOWNLOAD_BLK_SUBBLOCK_RSP` resets
  `block_timeoutTimer = 0` and calls `CO_CANsend()`; in the hub the frame only goes out at the next loop pass's
  `CO_CANmodule_process()` (`hold_flush_`).
- **The OD write is charged to that timer.** Before acknowledging a sub-block that doesn't fit the buffer, the server
  flushes the buffer to the OD (`validateAndWriteToOD()` -> `ProgramDownload::od_write()` -> backend `write()`). In
  `CANopenComponent::process_node_()` the time is taken *before* `CO_process()` (`last_us_ = now`), so the next pass's
  `dt` includes the whole OD write, plus the rest of both loop passes, and it lands on a timer that was reset at the end
  of that write.
- **On ESP32 the backend erases while it writes.** dimmer4 is an ESP32-S3 built with ESP-IDF 5.5.6, so the esp-idf
  OTA backend has `USE_OTA_BLOCK_ERASE_AHEAD` (IDF >= 5.4.2): `write()` calls `erase_ahead_()`, which erases up to the
  next 64 KiB boundary with `esp_partition_erase_range()` whenever a write goes past the erased area. That is one
  uninterruptible block erase per 64 KiB of image (5 for 320 KB, the first at the first write), inside the OD write
  above. The backend's own comment: "typically ~150 ms, seconds on aged flash" (it raises the watchdog timeout to 15 s
  for it). This doesn't depend on the size passed to `begin()`: the mapper's OTA erases the same way. (Older IDF:
  `OTA_WITH_SEQUENTIAL_WRITES`, a 4 KB sector at a time.)
- **The client waits longer than the server.** The add-on runs can2mqtt with `--sdo-response-timeout 2.0` (`run.sh`),
  so a server stall between 0.7 and 2 s doesn't make the client give up; canopen-asyncio's own default (0.3 s) would.

The sequence, sub-block k done, `W` = the OD write + loop time, W >= 700 ms:

1. Pass N: the server flushes sub-block k to the OD (takes W), queues ack(16), `block_seqno = 0`, timer 0.
2. Pass N+1: the ack goes out. `CO_process()` adds `dt` >= W >= 700 ms: sub-block timeout. The server queues **ack(0)**
   and again expects seqno 1.
3. The client got ack(16) and sends sub-block k+1, seqnos 1..16. Pass N+2 delivers them: in sequence for the server,
   accepted. ack(16).
4. The client reads the next response: ack(0). "0 of 16 received": it resends the same 16 segments
   (`_retransmit()`), seqnos 1..16 again, accepted again as sub-block k+2: **112 bytes duplicated**.
5. From now on the client is one acknowledgement ahead (each `_block_ack()` reads the ack of the previous sub-block),
   but every ack is a full 16, so neither side notices. At the block end `sizeTran` = `sizeInd` + 112 ->
   `0x06070012`.

CANopenNode has no way to tell the stale segments from a new sub-block: after a sub-block timeout any frame with seqno 1
starts the new one. The timeout is meant for a lost last segment; here it fires while the client's frames are still on
their way.

## Why no bad image could have been started

- The duplicated data also breaks CANopenNode's block CRC (the client's CRC skips retransmitted data, the server's
  covers everything it accepted); the size check just comes first.
- The node only computes the CRC-32 in `0x1F56`; can2mqtt compares it to the file's before writing start.
- The backend never got `end()`: the transfer didn't finish, so `ProgramDownload` stayed in `PHASE_RECEIVING` until the
  retry's stop / clear.

## What isn't known

- What stalled the node for >= 700 ms. The best candidate is one of the five 64 KiB block erases (~150 ms typically,
  up to seconds): one slow erase is enough. Others: blocking CAN sends (esp32_can's `tx_enqueue_timeout`), other
  components' loops on dimmer4. No node log from that time.
- Why that run had ~10x more retransmissions than its retry with the same image. Frames lost while the loop is stuck in
  an erase (the controller's RX queue overflows) would give a few per upload, as in the retry.
- The mapper's OTA (`0x3000`) can hit the same race: same CANopenNode server, same hub timing, same backend erases. Not
  seen there so far (the stm32 Zephyr nodes have a different backend and flash; the ESP32 nodes moved off it on
  2026-11-22).

## How to confirm

On the nucleo (or any hub node), make `ProgramDownload`'s backend write slow now and then, e.g. a `delay(800)` in
`CANopenOTAComponent::backend_write()` on every 50th call, and run a CAN OTA from can2mqtt with
`--sdo-response-timeout 2.0`. Expected: the transfer runs to 100 % and ends with `0x06070012`. With a delay under
~600 ms it should pass (a retransmission at most). Then check each fix below against the same test.

## Fix options

All in the hub (`../esphome`, `canopen-full`, then the open PR's cut), no CANopenNode fork change:

1. **Don't charge time spent inside `CO_process()` to the next pass**: take `last_us_` after `CO_process()`. OD write
   handlers (the OTA write, store / restore) then don't count towards any CANopenNode timer. General and small; the
   cost is that heartbeat production / consumer timeouts drift by the time spent in handlers (negligible). Touches code
   already merged upstream (PR 3), so it's a follow-up PR.
2. **Narrow**: restart the server's sub-block timer when its acknowledgement actually goes out, like the client side
   already does (`cli->timeoutTimer = 0` once the queued frame is sent, in `CANopenComponent::loop()`), and drop the
   `dt` from before it. Fixes this case only.
3. **A longer SDO server timeout** (the 1000 ms passed to `CO_CANopenInit()`): makes the race less likely, doesn't
   remove it, and the sub-block timeout must stay below the client's response timeout (2 s in the add-on), or a lost
   last segment makes the client abort first.

A client-side guard (can2mqtt / canopen-asyncio noticing an unexpected extra ack) would only detect it, and other
clients would still hit it.
