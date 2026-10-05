# Native plugin permissions on macOS

A successful SSH probe does not prove that the same plugin can be scanned or
loaded by a LaunchAgent. macOS attributes protected-file access to the responsible
application/process. The scanner and an independently launched host may therefore
need separate permission approval, even when their Unix user and executable code
are the same.

## Symptoms and diagnosis

- A disposable inventory probe expires, but an otherwise identical SSH probe
  succeeds.
- Sampling the **specific probe/spare host**, not the working instrument host,
  shows native plugin initialization blocked in file access. Surge XT may block
  in `SurgeStorage::refresh_wtlist` / `directory_iterator` / `open$NOCANCEL` while
  reading wavetable directories. This is different from an audio CPU overload.
- macOS privacy logs at the same timestamp identify the responsible process.
  A denied All Files preflight alone is not proof that this permission is needed:
  check narrower folder grants too. A stored permission must also match the
  running executable's code identity.

Surge XT's user content can live under `Documents/Surge Synth Team/Surge XT`.
Do not relocate or delete the user's presets merely to make a scanner pass.

## Recovery runbook

1. Identify the blocked process and responsible application from the sample and
   privacy logs. Leave healthy instrument/audio processes alone.
2. Approve the appropriate folder request in macOS, or enable its existing Files
   & Folders permission. If troubleshooting with Full Disk Access, approve only
   the identified executable, explicitly enable its switch, and remember this
   is a broader grant than Documents access.
3. Restart only the discovery service after approval to discard its failed-probe
   cooldown. Confirm a completed scan with the class advertised and no unresolved
   valid bundles before trying a load.
4. An independently launched spare host may require its own approval. After a
   timed-out load, inspect status before retrying: it may eventually finish,
   intentionally muted, without the caller having acknowledged activation.
5. If a spare host is still blocked and has no previously working instrument,
   restart only that spare process after approval. If the requested instance has
   completed loading, explicitly unload it before another load. Never displace a
   working host to repair a spare.
6. Verify acknowledged loading, stereo return routing, a bounded low-velocity
   note followed by note-off, and the original host's unchanged status. Receiving
   packets alone is not evidence of nonzero audio.

Never edit the TCC database, disable system privacy controls, or silently route
the operation through SSH to inherit a different application's permissions.
Ad-hoc code-signing identities can change on rebuild: avoid replacing a now-working
binary just to improve a diagnostic. A signed app-owned helper/onboarding boundary
is the durable packaging solution; permission approval remains an OS/user action.
