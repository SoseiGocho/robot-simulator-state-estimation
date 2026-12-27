const assert = require("node:assert");
const createModule = require("../../build/wasm/binding.js");

// Bounded config: dt=0.1, duration=0.5 → 5 steps, then the 6th returns null.
const config = JSON.stringify({
    simulator: { dt: 0.1, duration: 0.5, seed: 7,
                 initial_state: { x: 0.0, y: 0.0, theta: 0.0 } }
});

// Unbounded config: "duration": null → frames forever (parser change, Task 1).
const unbounded_config = JSON.stringify({
    simulator: { dt: 0.1, duration: null, seed: 7,
                 initial_state: { x: 0.0, y: 0.0, theta: 0.0 } }
});

async function main() {
    const Module = await createModule();

    // --- Bounded stepping: frames advance in time, terminal null ---
    Module.wasm_reset(config);
    const f0 = Module.wasm_step(1.0, 0.0);
    assert.ok(f0 !== null);
    assert.ok(f0.time > 0);
    let last = f0;
    for (let i = 1; i < 5; ++i) {
        const frame = Module.wasm_step(1.0, 0.0);
        assert.ok(frame !== null);
        assert.ok(frame.time > last.time);  // time advances monotonically
        last = frame;
    }
    assert.strictEqual(Module.wasm_step(1.0, 0.0), null);  // bounded termination

    // --- wasm_result: accumulated data with {time, ...} samples ---
    const result = Module.wasm_result();
    assert.ok(Array.isArray(result.trajectory));
    assert.ok(result.trajectory.length >= 6);  // t=0 through termination
    assert.strictEqual(typeof result.trajectory[0].time, "number");
    assert.ok(Array.isArray(result.observations));
    assert.ok(Array.isArray(result.estimates));
    assert.ok(Array.isArray(result.encoderObservations));
    assert.ok(Array.isArray(result.warnings));

    // --- Unbounded: 100 steps never return null ---
    Module.wasm_reset(unbounded_config);
    let prev_time = 0;
    for (let i = 0; i < 100; ++i) {
        const frame = Module.wasm_step(1.0, 0.0);
        assert.ok(frame !== null, `unbounded step ${i} returned null`);
        assert.ok(frame.time > prev_time);
        prev_time = frame.time;
    }

    // --- wasm_step before wasm_reset → catchable std::logic_error.
    // The static runner is per-module-instance, so use a fresh instance. ---
    const Fresh = await createModule();
    assert.throws(() => Fresh.wasm_step(1.0, 0.0), /reset/);

    console.log("STEP_RESULT_OK");
}

main().catch((err) => { console.error(err); process.exit(1); });