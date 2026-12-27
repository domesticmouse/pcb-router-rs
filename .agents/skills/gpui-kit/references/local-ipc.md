# Zero-Tokio Local `AF_UNIX` IPC in GPUI Kit

GPUI uses its own `BackgroundExecutor` (kqueue via `async-io` on macOS) and foreground macOS GCD main thread. Avoid pulling Tokio into the GUI binary.

## Dependencies

```toml
async-net = "2"
async-channel = "2"
futures-lite = "2"
futures-channel = "0.3"
```

## Architecture

1. **Single-instance socket ownership**: Acquire an exclusive non-blocking lock on a sibling lockfile (`ipc.lock`) using `std::fs::File::try_lock()` (stable in Rust 1.89+) before unlinking any stale `ipc.sock` and binding `async_net::unix::UnixListener::bind(&sock_path)` with `0o600` permissions.
2. **Background accept loop (`cx.background_executor()`)**:
   - Spawn the accept loop on `cx.background_executor()`.
   - For each connection, read newline-delimited JSON (`futures_lite::io::BufReader::read_line`), deserialize into a shared `Request` enum, and send `(Request, futures_channel::oneshot::Sender<Response>)` over a bounded `async_channel::bounded(64)`.
   - Await the `oneshot` reply, serialize `Response` + `\n`, and write/flush back to the Unix stream.
3. **Foreground GCD main-thread dispatcher (`cx.spawn`)**:
   ```rust
   let dispatcher_task = cx.spawn(async move |cx: &mut AsyncApp| {
       while let Ok(cmd) = rx.recv().await {
           let response = doc.update(cx, |state, cx| {
               // Run your app's domain/session mutation handler:
               let resp = state.handle_ipc_request(&cmd.request);
               cx.notify(); // live-refreshes every observing GPUI view immediately
               resp
           });
           let _ = cmd.reply.send(response);
       }
   });
   ```
4. **Keep alive in a `Global`**: Store `_lock_file: File` and `_dispatcher_task: Task<()>` in a struct implementing `gpui_kit::Global` and register it with `cx.set_global(...)`. Dropping the `Task` cancels the dispatcher; dropping the `File` releases the single-instance lock.
5. **Unified GUI + CLI undo**: Route GUI mutations through the exact same domain batch-apply method (e.g., your document's `apply_batch`) used by IPC requests so every GUI edit and every atomic CLI batch lives on one undo/redo stack (`Cmd+Z`) and marks the document dirty without auto-saving over IPC.
