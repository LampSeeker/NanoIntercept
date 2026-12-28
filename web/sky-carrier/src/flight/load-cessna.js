import factory from '@0x62/jsbsim-wasm/wasm/module';
import wasmUrl from '@0x62/jsbsim-wasm/wasm/binary?url';
import aircraft from './c172p/c172p.xml?url';
import engine from './c172p/eng_io320.xml?url';
import propeller from './c172p/prop_75in2f.xml?url';
import { createCessna } from './cessna.js';

export async function loadCessna() {
  const files = { 'aircraft/c172p/c172p.xml': aircraft, 'engine/eng_io320.xml': engine, 'engine/prop_75in2f.xml': propeller };
  await Promise.all(Object.entries(files).map(async ([path, url]) => {
    const response = await fetch(url);
    if (!response.ok) throw new Error(`${url}: ${response.status}`);
    files[path] = await response.text();
  }));
  return createCessna({ moduleFactory: factory, wasmUrl }, files);
}
