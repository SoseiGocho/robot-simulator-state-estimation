const assert = require("node:assert");
const createModule = require("../../build/wasm/binding.js");

const config = JSON.stringify({
    simulator: { dt: 0.05, duration: 1.0, seed: 42,
                 initial_state: { x: 1.0, y: 2.0, theta: 0.0 } },
    sensors: {
        gps: { enabled: true, period: 0.1 },
        encoders: { enabled: false }
    },
    estimator: { enabled: true, type: "ekf" }
});

// Estimator disabled → the frame's estimate / covariance must be null.
const no_estimator_config = JSON.stringify({
    simulator: { dt: 0.05, duration: 1.0, seed: 42,
                 initial_state: { x: 1.0, y: 2.0, theta: 0.0 } },
    sensors: {
        gps: { enabled: true, period: 0.1 },
        encoders: { enabled: false }
    },
    estimator: { enabled: false }
});

createModule().then((Module) => {
    const frame = Module.wasm_reset(config);
    assert.strictEqual(frame.time, 0);
    assert.deepStrictEqual(frame.trueState, [1.0, 2.0, 0.0]);  // [x, y, theta]
    // Estimator enabled → estimate / covariance exist at t=0
    assert.ok(Array.isArray(frame.estimate));
    assert.strictEqual(frame.estimate.length, 3);
    assert.ok(Array.isArray(frame.covariance));
    assert.strictEqual(frame.covariance.length, 9);  // 3x3 flattened row-major
    // GPS is enabled and t=0 is an observation due → gpsObs is a numeric array
    assert.ok(Array.isArray(frame.gpsObs));
    // Encoders disabled → encoderTicks is null
    assert.strictEqual(frame.encoderTicks, null);

    // Estimator disabled → estimate / covariance are null
    const no_est_frame = Module.wasm_reset(no_estimator_config);
    assert.strictEqual(no_est_frame.estimate, null);
    assert.strictEqual(no_est_frame.covariance, null);

    // Invalid config (unknown key) → wasm_reset throws, catchable from Node
    assert.throws(() => Module.wasm_reset(JSON.stringify({ unknown_key: 1 })));

    console.log("RESET_OK");
}).catch((err) => { console.error(err); process.exit(1); });