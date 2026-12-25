# WASM バインディング 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** C++ コア（`ExperimentRunner`）を WebAssembly としてブラウザから利用できるようにし、インタラクティブな WebUI の基盤となる embind バインディング層と、その前提となる config の unbounded duration 対応を実装する。

**Architecture:** C++ コアを Emscripten（`emcc`）で wasm にコンパイルし、embind で JavaScript に公開する。境界は ADR 2026-12-25-wasm-binding の決定どおり、`wasm_reset(json)` / `wasm_step(v, omega)` / `wasm_result()` の関数型・単一インスタンス API とする。config は JSON 文字列で受け取り、既存の `parse_experiment_config_json()` で検証する。`StepFrame` は JS 側に渡せるミラー構造体（`StepFrameView`）へ変換して返す。

**Tech Stack:** C++20、Emscripten（emcc 7.x、emsdk ソースビルド済み）、embind、nlohmann/json（既存・サードパーティ）、Node.js（バインディングのテスト）、GoogleTest（ネイティブのテスト）。

**Spec:** `document/architecture_decision_record/2026-12-25-wasm-binding.md`

## 重要な設計判断（レビュー時に確認されたい点）

以下は本計画が決定した事項であり、却下・変更の余地がある:

1. **WASM ビルドはネイティブの CMake preset とは別の経路（`wasm/build.sh`）とする。** 理由: Emscripten ツールチェーンを既存のルート `CMakeLists.txt`／preset に統合すると、ネイティブ build・CI（`cmake --preset debug/release`）に条件分岐が増えリスクになる。スモークテストで実証済みの `emcc` 直接呼び出しをスクリプト化すれば、ネイティブ build から独立して再現できる。トレードオフ: ビルドロジックが CMake の外に出る。WASM バインディングが成熟したら CMake preset への統合を再検討する。
2. **バインディング関連のファイルは新規トップレベルディレクトリ `wasm/` に隔離する**（`wasm/binding.cpp`、`wasm/build.sh`、`wasm/test/`）。ネイティブの `library/`・`source/`・`test/` と混ざらないようにするため。`AGENTS.md` の構造節に追記し、`wasm/.gitignore`（ホワイトリスト方式）を新設する。
3. **`StepFrameView` の表現:** ベクトルは `std::vector<double>`（`register_vector<double>` でバインド、スモークテスト実証済み）。covariance は行優先の平坦な 9 要素配列。optional は空のとき JS の `null`。フィールド名は `time` / `trueState` / `estimate` / `covariance` / `gpsObs` / `encoderTicks`。
4. **Node テストは `node` 直接実行**（`ctest` には統合しない）。ネイティブの GoogleTest とは別経路のため。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）。
- ネイティブビルドは必ず preset（`debug` / `release`）を使う。`CMAKE_BUILD_TYPE` を手動指定しない。WASM ビルドは本計画の `wasm/build.sh` が別経路。
- サブモジュール（Eigen3 / nlohmann_json / GoogleTest）は `third_party/` 配下。
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルを追加したら、そのディレクトリの `.gitignore` に `!/ファイル名` を追記する。
- ネイティブのテストは GoogleTest（`ctest --preset debug`）。WASM バインディングのテストは Node.js（`node` で直接実行）。
- コミット形式: `[add]` / `[fix]` / `[update]` / `[remove]` ＋ 英文の説明（動詞原形、末尾にピリオド）。Conventional Commits は使わない。
- embind のリンクには `-lembind` が必須（公式ドキュメントの標準要件）。include パスは `-I include -I third_party/eigen -I third_party/nlohmann_json/include`。静的ライブラリ `robot_simulator_state_estimation_lib` をバインドする際は `-Wl,--whole-archive ... -Wl,--no-whole-archive` が必要。

## Review Focus

仕様は以下を示唆するが、いずれも「境界を越えたとき」の失敗モードである。各項目所有タスクのテストで pin する。

- 不正な config JSON（スキーマ違反・未知キー・`dt <= 0`）を `wasm_reset` に渡したとき、C++ の例外が JS 側に伝播し捕捉できること（Task 3 でテスト）。
- `reset()` 前に `wasm_step` を呼んだとき、`std::logic_error` が JS 側に伝播すること（Task 4 でテスト）。
- 推定器無効の config のとき、フレームの `estimate` / `covariance` が `null` になること（Task 3 でテスト）。
- GPS 無効・エンコーダ無効のとき、対応する観測フィールドが `null` になること（Task 3 / Task 4 でテスト）。
- bounded 実行の終端に達したとき、`wasm_step` が `null`（C++ の `nullopt`）を返すこと（Task 4 でテスト）。
- unbounded 実行（`"duration": null`）のとき、`wasm_step` が有限回で終わらずフレームを供給し続けること（Task 1 と Task 4 でテスト）。

---

### Task 1: config パーサが unbounded duration を受理する

ADR 2026-12-25-wasm-binding の Decision 7。JSON の `"duration": null` を `std::nullopt`（unbounded）として受理する。これは WebUI のインタラクティブな開始・終了操作の前提であり、ネイティブの GoogleTest で単独テストできる。

**Files:**
- Modify: `library/config.cpp`
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: 既存 `bool parse_experiment_config_json(const std::string& json_text, ExperimentConfig& config, std::string& error)`
- Produces: `"duration": null` を与えたとき `config.simulation.duration == std::nullopt` になる。`"duration"` キー不在のときは従来どおり既定 10.0。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` にテストを追加する。仕様からの正確な値でアサートする。

```cpp
TEST(ConfigJson, NullDurationMeansUnbounded) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "duration": null, "seed": 42 }
    })";
    ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(parse_experiment_config_json(json, config, error)) << error;
    EXPECT_FALSE(config.simulation.duration.has_value());
}

TEST(ConfigJson, AbsentDurationKeepsDefault) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "seed": 42 }
    })";
    ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(parse_experiment_config_json(json, config, error)) << error;
    ASSERT_TRUE(config.simulation.duration.has_value());
    EXPECT_DOUBLE_EQ(*config.simulation.duration, 10.0);
}
```

注: トップレベルのキーは `simulator` である（C++ のメンバ名は `config.simulation`）。全フィールドは省略可能で、既定値は CLI の既定と一致する。有効な config の正確な組み立て方は既存の `test_config.cpp` のテストを参照されたい。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: `NullDurationMeansUnbounded` が FAILする。現状のパーサは `"duration": null` を `read_optional_number` で数値として解釈しようとしてエラーを返すため。

- [ ] **Step 3: `library/config.cpp` の simulation パースに null 処理を実装する**

`sim` オブジェクトの `"duration"` キーを処理する箇所（現状 L134 付近の `read_optional_number(sim, "duration", ...)`）で、`read_optional_number` を呼ぶ前に `sim.contains("duration") && sim["duration"].is_null()` を判定する（`sim.at("duration")` はキー不在時に例外を投げるため、必ず `contains` でキーの存在を確認すること）。null のときは `config.simulation.duration = std::nullopt;` を設定して数値パースをスキップする。キー不在・数値のときは従来どおり。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: PASS（新規 2 テスト＋既存テストすべて）。

- [ ] **Step 5: コミットする**

```bash
git add library/config.cpp test/test_config.cpp
git commit -m "[add] Accept null JSON duration as unbounded in config parser."
```

---

### Task 2: WASM ビルド パイプラインと Node テストハーネス

`wasm/build.sh` でバインディングを wasm にビルドし、Node からモジュールを読み込んで最小のエクスポートを呼べることを実証する。後のタスクの土台となる。

**Files:**
- Create: `wasm/binding.cpp`（最小の embind エクスポート）
- Create: `wasm/build.sh`
- Create: `wasm/test/harness.test.js`
- Create: `wasm/.gitignore`（ホワイトリスト方式）
- Modify: `AGENTS.md`（構造節に `wasm/` を追記）

**Interfaces:**
- Produces: `bash wasm/build.sh` が `wasm/binding.wasm` と `wasm/binding.js` を生成する。Node から `Module.wasm_version()`（定数文字列を返す）が呼べる。

- [ ] **Step 1: 失敗するテストを書く（Node ハーネス）**

`wasm/test/harness.test.js`:

```js
const assert = require("node:assert");
const createModule = require("../binding.js");

createModule().then((Module) => {
    assert.strictEqual(typeof Module.wasm_version, "function");
    assert.strictEqual(Module.wasm_version(), "0.0.1");
    console.log("HARNESS_OK");
}).catch((err) => { console.error(err); process.exit(1); });
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `bash wasm/build.sh && node wasm/test/harness.test.js`
Expected: FAIL（`binding.cpp` / `build.sh` がまだ無いため）。

- [ ] **Step 3: `wasm/binding.cpp` と `wasm/build.sh` を実装する**

`wasm/binding.cpp` は最小の embind バインディングを置く。`#include <emscripten/bind.h>` と `#include "robot_simulator_state_estimation/experiment_runner.hpp"`（ヘッダグラフが wasm でコンパイル可能ことを確認するため）、`EMSCRIPTEN_BINDINGS` マクロで `function("wasm_version", []{ return std::string("0.0.1"); })` を登録する。

`wasm/build.sh` はスモークテストで実証済みの呼び出し形を使う:

```bash
#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."   # リポジトリルート
emcc -O2 -std=c++20 \
    -I include -I third_party/eigen -I third_party/nlohmann_json/include \
    wasm/binding.cpp \
    library/config.cpp library/csv_writer.cpp library/metrics.cpp \
    -I library \
    -lembind \
    -sALLOW_MEMORY_GROWTH=1 -sMODULARIZE=1 -sEXPORT_NAME=createModule \
    -o wasm/binding.js
```

注: `experiment_runner.hpp` は header-only なのでライブラリ側の実装は `config.cpp` ほかで足りる是否在は実装時に確認すること（`NoisySimulator` 等が library 側シンボルを必要とすれば対応ソースを追加する）。emsdk の環境変数（`EMSDK` / `EMSDK_NODE`）は実行環境が設定済みであること。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `bash wasm/build.sh && node wasm/test/harness.test.js`
Expected: `HARNESS_OK` が出力され終了コード 0。

- [ ] **Step 5: コミットする**

```bash
git add wasm/ AGENTS.md
git commit -m "[add] Add WASM build pipeline and node test harness."
```

注: `wasm/.gitignore` はホワイトリスト方式（`*` + `!*/` + `!/.gitignore` + `!/binding.cpp` + `!/build.sh` + `!/test/harness.test.js`）。ビルド生成物（`binding.wasm` / `binding.js`）はコミットしない。

---

### Task 3: StepFrameView ミラーと wasm_reset

`StepFrame` を JS に渡せる `StepFrameView` へ変換し、`wasm_reset(json)` を実装する。t=0 のフレームを返す。

**Files:**
- Modify: `wasm/binding.cpp`（`StepFrameView` 構造体・変換・`wasm_reset`・embind 登録）
- Test: `wasm/test/reset.test.js`
- Modify: `wasm/.gitignore`（`!/test/reset.test.js` を追記）

**Interfaces:**
- Consumes: Task 2 のビルド パイプラインとハーネス。Task 1 の unbounded duration パース（unbounded config のテストに使用）。
- Produces: `Module.wasm_reset(jsonString) -> StepFrameView`。`StepFrameView` は `{ time: number, trueState: number[3], estimate: number[3]|null, covariance: number[9]|null, gpsObs: number[2]|null, encoderTicks: number[2]|null }`。

- [ ] **Step 1: 失敗するテストを書く**

`wasm/test/reset.test.js`: 決定性のある config（シード固定・bounded・推定器有効）で `wasm_reset` を呼び、t=0 フレームのアサートする。

```js
const assert = require("node:assert");
const createModule = require("../binding.js");

const config = JSON.stringify({
    simulator: { dt: 0.05, duration: 1.0, seed: 42,
                 initial_state: { x: 1.0, y: 2.0, theta: 0.0 } },
    sensors: {
        gps: { enabled: true, period: 0.1 },
        encoders: { enabled: false }
    },
    estimator: { enabled: true, type: "ekf" }
});

createModule().then((Module) => {
    const frame = Module.wasm_reset(config);
    assert.strictEqual(frame.time, 0);
    assert.deepStrictEqual(frame.trueState, [1.0, 2.0, 0.0]);  // [x, y, theta]
    // 推定器有効 → t=0 で estimate / covariance が存在する
    assert.ok(Array.isArray(frame.estimate));
    assert.strictEqual(frame.estimate.length, 3);
    assert.ok(Array.isArray(frame.covariance));
    assert.strictEqual(frame.covariance.length, 9);  // 3x3 を行優先で平坦化
    // GPS は有効で t=0 が観測 due → gpsObs は数値配列
    assert.ok(Array.isArray(frame.gpsObs));
    // エンコーダ無効 → encoderTicks は null
    assert.strictEqual(frame.encoderTicks, null);
    console.log("RESET_OK");
}).catch((err) => { console.error(err); process.exit(1); });
```

注: トップレベルのキーは `simulator`、`initial_state` はオブジェクト `{x,y,theta}` である。推定器を有効化してエンコーダを無効にすると、予測は指令制御を使う（警告が記録されるがフレームには影響しない）。有効化キーの正確な形は既存の `test_config.cpp` のテストを参照されたい。

追加テスト（Review Focus 対応）:
- 推定器無効の config → `frame.estimate === null` かつ `frame.covariance === null`。
- 不正な config JSON（未知キー）→ `wasm_reset` が例外を投げ、Node 側で `assert.throws` 捕捉できる。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `bash wasm/build.sh && node wasm/test/reset.test.js`
Expected: FAIL（`wasm_reset` 未実装）。

- [ ] **Step 3: `wasm/binding.cpp` に StepFrameView と wasm_reset を実装する**

`StepFrameView` 構造体（`time` double、`trueState`/`estimate`/`covariance`/`gpsObs`/`encoderTicks` は `std::vector<double>` または `std::optional<std::vector<double>>`）を定義し、`StepFrame` → `StepFrameView` の変換関数（Eigen ベクトルを `std::vector<double>` へ、covariance を行優先平坦 9 要素へ、`nullopt` は空 optional へ）を書く。`wasm_reset(const std::string& json)` は: (1) `parse_experiment_config_json(json, config, error)` を呼び、失敗時に `std::runtime_error(error)` を投げる、(2) 静的な `ExperimentRunner` インスタンスを `reset(config)` する、(3) 返った `StepFrame` を `StepFrameView` に変換して返す。embind 登録は `value_object<StepFrameView>`・`register_vector<double>("VectorDouble")`・`register_optional<...>`・`function("wasm_reset", &wasm_reset)`。例外伝播のため `-fexceptions`（build.sh に追加、または `-sDISABLE_EXCEPTION_CATCHING=0`）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `bash wasm/build.sh && node wasm/test/reset.test.js`
Expected: `RESET_OK`、終了コード 0。全アサート PASS。

- [ ] **Step 5: コミットする**

```bash
git add wasm/binding.cpp wasm/test/reset.test.js wasm/.gitignore wasm/build.sh
git commit -m "[add] Add StepFrameView mirror and wasm_reset binding."
```

---

### Task 4: wasm_step と wasm_result

`wasm_step(v, omega)` と `wasm_result()` を実装する。インタラクティブな進行と、終端後のデータ取得を可能にする。

**Files:**
- Modify: `wasm/binding.cpp`
- Test: `wasm/test/step_result.test.js`
- Modify: `wasm/.gitignore`（`!/test/step_result.test.js` を追記）

**Interfaces:**
- Consumes: Task 3 の `StepFrameView`・静的 runner・`wasm_reset`。
- Produces: `Module.wasm_step(v, omega) -> StepFrameView | null`（bounded 終端で `null`）。`Module.wasm_result() -> { trajectory, observations, estimates, encoderObservations, warnings }`（各々は `{time, ...}` の配列、warnings は文字列配列）。

- [ ] **Step 1: 失敗するテストを書く**

`wasm/test/step_result.test.js`: bounded config で `wasm_reset` の後に `wasm_step` を有限回呼び、フレームが時間順に進むこと・終端で `null` が返ること・`wasm_result()` が蓄積データを返すことをアサートする。

```js
const assert = require("node:assert");
const createModule = require("../binding.js");

const config = JSON.stringify({
    simulator: { dt: 0.1, duration: 0.5, seed: 7,
                 initial_state: { x: 0.0, y: 0.0, theta: 0.0 } }
});

createModule().then((Module) => {
    Module.wasm_reset(config);
    const f0 = Module.wasm_step(1.0, 0.0);
    assert.ok(f0 !== null);
    assert.ok(f0.time > 0);
    // dt=0.1, duration=0.5 → 5 step で終端。6 回目は null。
    let last = f0;
    for (let i = 1; i < 5; ++i) last = Module.wasm_step(1.0, 0.0);
    assert.strictEqual(Module.wasm_step(1.0, 0.0), null);  // 終端
    const result = Module.wasm_result();
    assert.ok(Array.isArray(result.trajectory));
    assert.ok(result.trajectory.length >= 6);  // t=0 〜 終端
    console.log("STEP_RESULT_OK");
}).catch((err) => { console.error(err); process.exit(1); });
```

注: 制御入力は `wasm_step(v, omega)` の引数として渡す（config の `simulator.v` / `w` はバッチ `run()` 用の既定値であり、`step()` には関係しない）。step 回数と終端は `ExperimentRunner::step()` の bounded セマンティクス（`duration/dt` step で `nullopt`）に従う。

追加テスト（Review Focus 対応）:
- `wasm_reset` 前に `wasm_step` → 例外（`std::logic_error`）が Node 側で捕捉できる。
- unbounded config（`"duration": null`）→ `wasm_step` が所定回数（例 100 回）呼んでも `null` にならずフレームを返し続ける。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `bash wasm/build.sh && node wasm/test/step_result.test.js`
Expected: FAIL（`wasm_step` / `wasm_result` 未実装）。

- [ ] **Step 3: `wasm/binding.cpp` に wasm_step と wasm_result を実装する**

`wasm_step(double v, double omega)`: 静的 runner が未初期化なら `std::logic_error("step() requires reset() first")`（`ExperimentRunner::step` が既に投げるのを利用してもよい）。`Control{v, omega}` を作り `runner.step(control)` を呼び、`nullopt` なら JS `null`、フレームなら `StepFrameView` に変換して返す。`wasm_result()`: `runner.result()` を呼び、`ExperimentResult` の各ベクトルを JS 配列（`TrajectoryPoint`/`ObservationSample`/`EstimateSample`/`EncoderSample` は `{time, ...}` オブジェクト、warnings は文字列配列）に変換して返す。embind 登録に `function("wasm_step", ...)`・`function("wasm_result", ...)`・必要な `value_object`／`register_vector` を追加する。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `bash wasm/build.sh && node wasm/test/step_result.test.js`
Expected: `STEP_RESULT_OK`、終了コード 0。全アサート PASS。

- [ ] **Step 5: コミットする**

```bash
git add wasm/binding.cpp wasm/test/step_result.test.js wasm/.gitignore
git commit -m "[add] Add wasm_step and wasm_result bindings."
```