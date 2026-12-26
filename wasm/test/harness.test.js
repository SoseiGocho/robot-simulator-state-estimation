const assert = require("node:assert");
const createModule = require("../../build/wasm/binding.js");

createModule().then((Module) => {
    assert.strictEqual(typeof Module.wasm_version, "function");
    assert.strictEqual(Module.wasm_version(), "0.0.1");
    console.log("HARNESS_OK");
}).catch((err) => { console.error(err); process.exit(1); });