let core;

self.addEventListener('message', async ({ data: { id, url, parameters } }) => {
  try {
    core ??= import(/* @vite-ignore */ url).then(({ default: initialize }) => initialize());
    const wasm = await core;
    const pointer = wasm._replay_run(parameters.confidence, parameters.weight, parameters.occlusionFrames);
    if (!pointer) throw new Error('The C++ core returned no valid frames.');
    const replay = JSON.parse(wasm.UTF8ToString(pointer));
    replay.source = 'C++ / WebAssembly sensor bench';
    self.postMessage({ id, replay });
  } catch (error) {
    self.postMessage({ id, error: error.message });
  }
});
