# 乱数ストリーム（RngStreams）実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** マスターシードから名前ベースで導出する乱数ストリーム集合 `RngStreams` を導入し、プロセスノイズ・GPS 観測ノイズをコンポーネント×軸粒度の独立ストリームに分離する。

**Architecture:** `rng_streams.hpp` に FNV-1a 64-bit + splitmix64 による決定論的シード導出と、名前→`std::mt19937` の遅延生成マップを所有する `RngStreams` を置く。ノイズモデルは RNG を所有せず、構築時に軸別ストリームのフル名を受け取り、注入された `RngStreams&` から描画する。ストリーム名はすべて `rng_stream_names` のコンパイル時定数（有効なノイズ種別の集合は config.cpp の検証がリテラルで静的に閉じているため網羅列挙可能）で、実行時の文字列合成は行わない。`ExperimentRunner` が唯一の所有者。

**Tech Stack:** C++20, CMake（preset のみ）, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-19-rng-streams.md`（ADR: 乱数ストリームの名前ベース導出とコンポーネント×軸粒度の採用）

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う
- 各ディレクトリはホワイトリスト方式 `.gitignore`。新規ファイルは `include/robot_simulator_state_estimation/.gitignore` / `test/.gitignore` に `!/ファイル名` を追記する
- コミットメッセージは `[add] / [fix] / [update] / [remove] 英文説明.` 形式（動詞原形・末尾ピリオド）
- ストリーム名の制定: GPS 観測ノイズ `"sensor.gps.noise.<type>.<x|y>"`、プロセスノイズ `"simulator.process.<x|y|theta>"`。名前は改名・再利用しない
- 導出関数: `derive_stream_seed(master, name)` = `splitmix64(master ^ fnv1a64(name))` を `uint32` 切り詰め。`std::hash<std::string>` は使用禁止（実装定義）
- 保存済みシードの再生成結果が変わることを許容する（移行パスは作らない）

## Review Focus

- **`create_noise_model` の `types` 重複は拒否しなければならない**: 同一種別の重複が許されると両者が同一ストリームを共有し、描画順序依存（ADR 問題2）が黙って再導入される → Task 3 Step 1 のテストが所有
- **導出値は compiler・stdlib バージョンに依存してはならない**: golden value を固定値でアサートする（`std::hash` 回帰の防止）→ Task 1 Step 1 のテストが所有
- **`RngStreams::stream()` の参照は後続の `stream()` 呼び出しでinvalidatedされてはならない**: 遅延生成マップの要素参照の安定性（`std::map` は保証するが、テストで固定する）→ Task 1 Step 1 のテストが所有
- **ノイズ構成変更がプロセスノイズの実装を変えてはならない**: 同一シード・同一プロセスノイズ設定で GPS `types` が異なれば軌跡（trajectory CSV）は一致する → Task 3 の回帰テストと Task 4 の E2E が所有

---

### Task 1: `RngStreams`（導出関数・ストリーム集合・名前定数）

**Files:**
- Create: `include/robot_simulator_state_estimation/rng_streams.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/rng_streams.hpp`）
- Test: `test/test_rng_streams.cpp`（Create）
- Modify: `test/CMakeLists.txt`、`test/.gitignore`（`!/test_rng_streams.cpp`）

**Interfaces:**
- Consumes: なし（先行タスクなし）
- Produces（Task 2・3 が依存する正確なシグネチャ）:

```cpp
namespace robot_simulator_state_estimation {

constexpr std::uint64_t fnv1a64(std::string_view s);
constexpr std::uint64_t splitmix64(std::uint64_t x);
inline std::uint32_t derive_stream_seed(std::uint32_t master_seed, std::string_view name);

class RngStreams {
public:
    explicit RngStreams(std::uint32_t master_seed);
    // 名前ごとの std::mt19937 を遅延生成して返す。参照は後続の
    // stream() 呼び出し（マップ要素の追加）でも invalidated されない。
    std::mt19937& stream(std::string_view name);

private:
    std::uint32_t master_seed_;
    std::map<std::string, std::mt19937> streams_;
};

namespace rng_stream_names {
// プロセスノイズ（フル名）
inline constexpr std::string_view process_x = "simulator.process.x";
inline constexpr std::string_view process_y = "simulator.process.y";
inline constexpr std::string_view process_theta = "simulator.process.theta";
// GPS 観測ノイズ（コンポーネント種別×軸、フル名）。有効な種別の集合は
// config.cpp の検証とファクトリの分岐がリテラルで静的に閉じているため、
// 全名を網羅列挙する。実行時の文字列合成は行わない。
inline constexpr std::string_view gps_gaussian_x = "sensor.gps.noise.gaussian.x";
inline constexpr std::string_view gps_gaussian_y = "sensor.gps.noise.gaussian.y";
inline constexpr std::string_view gps_uniform_x = "sensor.gps.noise.uniform.x";
inline constexpr std::string_view gps_uniform_y = "sensor.gps.noise.uniform.y";
inline constexpr std::string_view gps_spike_x = "sensor.gps.noise.spike.x";
inline constexpr std::string_view gps_spike_y = "sensor.gps.noise.spike.y";
}  // namespace rng_stream_names

}  // namespace robot_simulator_state_estimation
```

- `stream(name)` の実装: `streams_.emplace(std::string(name), derive_stream_seed(master_seed_, name))` のイテレータ参照を返す（`std::map` はノードベースなので参照は安定）。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_rng_streams.cpp` に以下を書く（golden value は ADR の導出関数から計算した固定値）:

```cpp
TEST(RngStreams, DeriveStreamSeedGoldenValues) {
    // FNV-1a 64-bit + splitmix64。compiler 非依存の固定値を pins する。
    EXPECT_EQ(derive_stream_seed(42, "sensor.gps.noise.gaussian.x"), 451902091u);
    EXPECT_EQ(derive_stream_seed(42, "sensor.gps.noise.gaussian.y"), 758902660u);
    EXPECT_EQ(derive_stream_seed(42, "simulator.process.x"), 1903166517u);
    EXPECT_EQ(derive_stream_seed(0, "sensor.gps.noise.gaussian.x"), 1320389902u);
}

TEST(RngStreamNames, ConstantsMatchAdoptedNames) {
    // ADR: 名前は改名・再利用しない。定数値を固定する（golden value テストは
    // リテラルを直接渡すため、定数の変更を検知できない）
    EXPECT_EQ(rng_stream_names::process_x, "simulator.process.x");
    EXPECT_EQ(rng_stream_names::process_y, "simulator.process.y");
    EXPECT_EQ(rng_stream_names::process_theta, "simulator.process.theta");
    EXPECT_EQ(rng_stream_names::gps_gaussian_x, "sensor.gps.noise.gaussian.x");
    EXPECT_EQ(rng_stream_names::gps_gaussian_y, "sensor.gps.noise.gaussian.y");
    EXPECT_EQ(rng_stream_names::gps_uniform_x, "sensor.gps.noise.uniform.x");
    EXPECT_EQ(rng_stream_names::gps_uniform_y, "sensor.gps.noise.uniform.y");
    EXPECT_EQ(rng_stream_names::gps_spike_x, "sensor.gps.noise.spike.x");
    EXPECT_EQ(rng_stream_names::gps_spike_y, "sensor.gps.noise.spike.y");
}

TEST(RngStreams, SameMasterAndNameGiveSameSequence) {
    RngStreams a(42), b(42);
    EXPECT_EQ(a.stream("simulator.process.x")(), b.stream("simulator.process.x")());
}

TEST(RngStreams, DifferentNamesGiveDifferentSequences) {
    RngStreams s(42);
    // 別名のストリームは同一の最初の値を生成しない（導出シードの衝突でないこと）
    EXPECT_NE(s.stream("simulator.process.x")(), s.stream("sensor.gps.noise.gaussian.x")());
}

TEST(RngStreams, StreamReferenceStableAcrossInsertions) {
    RngStreams s(42);
    std::mt19937* first = &s.stream("simulator.process.x");
    s.stream("sensor.gps.noise.gaussian.x");  //マップ要素を追加
    EXPECT_EQ(&s.stream("simulator.process.x"), first);
}

TEST(RngStreams, DifferentMastersGiveDifferentSequences) {
    RngStreams a(42), b(43);
    EXPECT_NE(a.stream("simulator.process.x")(), b.stream("simulator.process.x")());
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_rng_streams && ctest --preset debug -R test_rng_streams`
Expected: コンパイルエラー（`rng_streams.hpp` 未作成）— valid な RED。`test/CMakeLists.txt` に `add_executable` / `target_link_libraries` / `add_test` を追加済みであること。

- [ ] **Step 3: `include/robot_simulator_state_estimation/rng_streams.hpp` を実装する**

上記 Interfaces のシグネチャで作る。アルゴリズムのみ:

```cpp
constexpr std::uint64_t fnv1a64(std::string_view s) {
    std::uint64_t h = 0xcbf29ce484222325ull;
    for (char c : s) {
        h ^= static_cast<std::uint8_t>(c);
        h *= 0x100000001b3ull;
    }
    return h;
}

constexpr std::uint64_t splitmix64(std::uint64_t x) {
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}
```

`stream(name)` は `std::map<std::string, std::mt19937>` への lazy emplace。`rng_stream_names` のフル名定数 9 本も同じヘッダに置く。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_rng_streams && ctest --preset debug -R test_rng_streams`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/rng_streams.hpp \
    include/robot_simulator_state_estimation/.gitignore \
    test/test_rng_streams.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add RngStreams with name-based deterministic seed derivation."
```

---

### Task 2: プロセスノイズ経路の移行（ProcessNoiseModel / NoisySimulator / ExperimentRunner）

**Files:**
- Modify: `include/robot_simulator_state_estimation/process_noise.hpp`
- Modify: `include/robot_simulator_state_estimation/noisy_simulator.hpp`
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Test: `test/test_process_noise.cpp`、`test/test_noisy_simulator.cpp`、`test/test_experiment_runner.cpp`（既存の更新）

**Interfaces:**
- Consumes: Task 1 の `RngStreams`・`rng_stream_names::process_x` / `process_y` / `process_theta`
- Produces:
  - `ProcessNoiseModel::apply(const State& state, double dt, RngStreams& streams) const`（`std::mt19937&` を置換）
  - `GaussianProcessNoise(double sigma_x, double sigma_y, double sigma_theta)`（シグネチャ据え置き。軸名はフル名定数 `rng_stream_names::process_x` / `process_y` / `process_theta` を直接使用するため、接頭辞引数は不要）
  - `create_process_noise_model(const ProcessNoiseConfig&)` はシグネチャ据え置き（モデルが定数を直接使うため、渡すものはなし）
  - `NoisySimulator` のコンストラクタ引数 `std::mt19937& rng` → `RngStreams& streams`（メンバは `RngStreams* streams_`、非所有のまま）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_process_noise.cpp` の既存テストを新シグネチャに更新し、以下を追加する:

```cpp
TEST(GaussianProcessNoise, PerAxisStreamsAreIndependent) {
    // x の sigma のみを有効化。y/theta のストリームは描画されない（値不変）
    RngStreams streams(42);
    GaussianProcessNoise noise(1.0, 0.0, 0.0);
    const State s = State::Zero();
    const State p1 = noise.apply(s, 0.1, streams);
    EXPECT_NE(p1[0], 0.0);
    EXPECT_EQ(p1[1], 0.0);
    EXPECT_EQ(p1[2], 0.0);
}

TEST(GaussianProcessNoise, SameSeedSameStreamsReproducible) {
    RngStreams a(42), b(42);
    GaussianProcessNoise noise(0.5, 0.5, 0.1);
    const State s = State::Zero();
    EXPECT_EQ(noise.apply(s, 0.1, a), noise.apply(s, 0.1, b));
}
```

`test/test_noisy_simulator.cpp`・`test/test_experiment_runner.cpp` は `std::mt19937` を直接構築している箇所を `RngStreams` に更新する（既存の再現性テストは same-config → same-result のまま成立するはず）。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug -R "ProcessNoise|NoisySimulator|ExperimentRunner"`
Expected: コンパイルエラー（シグネチャ不一致）— valid な RED

- [ ] **Step 3: 実装する**

1. `process_noise.hpp`: 純粋仮想と `GaussianProcessNoise::apply` を新シグネチャに変更（コンストラクタは据え置き）。`apply` は sigma > 0 の軸のみ `streams.stream(rng_stream_names::process_x)` / `process_y` / `process_theta` から描画（x → y → theta の順序は残るが、軸別ストリームのため他軸の実現に影響しない）。クラスコメントの「消費順序が RNG に依存する」記述を削除し、軸別ストリームである旨を追記。
2. `noisy_simulator.hpp`: 引数とメンバを `RngStreams&` / `RngStreams*` に変更。`step()` は `process_noise_->apply(simulator_.state(), dt_, *streams_)`。
3. `experiment_runner.hpp`: メンバ `process_rng_` / `gps_rng_`（`std::mt19937`）を削除し、`RngStreams rng_streams_` を 1 つ追加（宣言順は `simulator_` の前を維持 — 非所有参照の寿命注释も更新）。`NoisySimulator` 構築に `rng_streams_` を渡す。**GPS 経路（`gps_noise_->apply(obs, gps_rng_)`）は本タスクでは `gps_rng_` を残すため、`gps_rng_(config.simulation.seed)` のメンバ初期化は当面維持する**（Task 3 で削除）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug -R "ProcessNoise|NoisySimulator|ExperimentRunner"`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/process_noise.hpp \
    include/robot_simulator_state_estimation/noisy_simulator.hpp \
    include/robot_simulator_state_estimation/experiment_runner.hpp \
    test/test_process_noise.cpp test/test_noisy_simulator.cpp test/test_experiment_runner.cpp
git commit -m "[update] Draw process noise from per-axis named RngStreams."
```

---

### Task 3: 観測ノイズ経路の移行（NoiseModel / create_noise_model / ExperimentRunner GPS 経路）

**Files:**
- Modify: `include/robot_simulator_state_estimation/noise_model.hpp`
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Test: `test/test_noise_model.cpp`、`test/test_experiment_runner.cpp`（既存の更新）

**Interfaces:**
- Consumes: Task 1 の `RngStreams`・GPS フル名定数（`gps_gaussian_x` ほか 6 本）、Task 2 の `ExperimentRunner::rng_streams_`
- Produces:
  - `NoiseModel::apply(const Observation& clean, RngStreams& streams) const`（`std::mt19937&` を置換）
  - `GaussianNoise(double sigma, std::string_view name_x, std::string_view name_y)` / `UniformNoise(double range, std::string_view name_x, std::string_view name_y)` / `SpikeNoise(double probability, double sigma, std::string_view name_x, std::string_view name_y)`（軸別フル名を取る。文字列合成なし。SpikeNoise の coin と normal は同一軸ストリームから描画する）
  - `create_noise_model(const NoiseConfig&)`: シグネチャ据え置き。既存の type 分岐が各コンポーネントに `rng_stream_names` の GPS フル名定数を渡す。`types` に重複があれば `std::invalid_argument`（config.cpp の検証層は既に重複を拒否済み — ファクトリ側の検査はプログラムから直接構築する経路の防御。ADR: 同一ストリーム共有による順序依存の再導入防止）
  - `CompositeNoise` はコンポーネントへ `streams` をそのまま転送する（自前のストリーム名を持たない）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_noise_model.cpp` の既存テストを新シグネチャに更新し、以下を追加する:

```cpp
TEST(CreateNoiseModel, DuplicateTypesRejected) {
    NoiseConfig cfg;
    cfg.types = {"gaussian", "gaussian"};
    EXPECT_THROW(create_noise_model(cfg), std::invalid_argument);
}

TEST(GaussianNoise, CompositionOrderDoesNotAffectRealization) {
    // ["gaussian"] と ["gaussian","spike"] で gaussian の描画が一致する
    // （CompositeNoise の順序依存が解消したことの回帰テスト）
    NoiseConfig g_only; g_only.types = {"gaussian"}; g_only.sigma = 1.0;
    NoiseConfig g_spike; g_spike.types = {"gaussian", "spike"};
    g_spike.sigma = 1.0; g_spike.spike_probability = 1.0; g_spike.spike_sigma = 2.0;
    RngStreams a(42), b(42);
    const Observation clean = Observation::Zero();
    EXPECT_EQ(create_noise_model(g_only)->apply(clean, a),
              create_noise_model(g_spike)->apply(clean, b));
}
```

`test/test_experiment_runner.cpp` に以下を追加する:

```cpp
TEST(ExperimentRunner, GpsCompositionDoesNotAffectTrajectory) {
    // 同一シード・同一プロセスノイズで GPS types が異なれば軌跡は一致する
    // （Review Focus: ノイズ構成変更がプロセスノイズの実装を変えないこと）
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug -R "NoiseModel|ExperimentRunner"`
Expected: コンパイルエラー（シグネチャ不一致）— valid な RED

- [ ] **Step 3: 実装する**

1. `noise_model.hpp`: 純粋仮想・全コンポーネント・`CompositeNoise` を新シグネチャに変更。各コンポーネントは構築時与えられた軸別フル名（`name_x_` / `name_y_`）から描画。`create_noise_model` の既存 type 分岐で各コンポーネントに `rng_stream_names` の GPS フル名定数を渡し、重複 type を検出して `std::invalid_argument`。`CompositeNoise` のコメントから「 listed order fixes the order in which randomness is consumed」を削除し、コンポーネント別ストリーム化を明記。
2. `experiment_runner.hpp`: `gps_noise_` の構築を `create_noise_model(config.sensors.gps.noise)` に変更（シグネチャ据え置きのため呼び出し形は不変）。`compute_observation` 内の `gps_noise_->apply(obs, gps_rng_)` → `gps_noise_->apply(obs, rng_streams_)`。メンバ `gps_rng_` とその初期化・寿命注释を削除。
3. 他呼び出し箇所（テスト含む）を grep で全て新シグネチャに更新: `grep -rn "create_noise_model\|->apply(" test/ include/ library/ source/`

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全テスト PASS（`test_rng_streams` を含む）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/noise_model.hpp \
    include/robot_simulator_state_estimation/experiment_runner.hpp \
    test/test_noise_model.cpp test/test_experiment_runner.cpp
git commit -m "[update] Draw GPS observation noise from per-component per-axis named streams."
```

---

### Task 4: 全体回帰と E2E 検証

**Files:**
- Modify: なし（検証のみ。問題が見つかった場合は所有タスクへ差し戻す）

**Interfaces:**
- Consumes: Task 1–3 の全成果物
- Produces: なし

- [ ] **Step 1: フルテストスイートを実行する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全 PASS。Release preset でも同様に実行する: `cmake --preset release && cmake --build --preset release --parallel && ctest --preset release`

- [ ] **Step 2: E2E — 同一シードの再現性を確認する**（出力は `/tmp/opencode` へ）

```bash
./build/debug/source/robot_simulator_state_estimation \
    --config <gpsノイズ有効な設定.json> --seed 42 \
    --output /tmp/opencode/rng-a.csv --gps-output /tmp/opencode/rng-a_gps.csv
./build/debug/source/robot_simulator_state_estimation \
    --config <同じ設定.json> --seed 42 \
    --output /tmp/opencode/rng-b.csv --gps-output /tmp/opencode/rng-b_gps.csv
diff /tmp/opencode/rng-a.csv /tmp/opencode/rng-b.csv && diff /tmp/opencode/rng-a_gps.csv /tmp/opencode/rng-b_gps.csv
# Expected: 差分なし（same seed → same result）
```

- [ ] **Step 3: E2E — ノイズ構成変更がプロセスノイズを変えないことを確認する**

Step 2 の設定の `sensors.gps.noise.types` に `"spike"` を追加した別設定ファイルを用意し、同シード 42 で実行する:

```bash
./build/debug/source/robot_simulator_state_estimation \
    --config <spike追加の設定.json> --seed 42 \
    --output /tmp/opencode/rng-spike.csv --gps-output /tmp/opencode/rng-spike_gps.csv
diff /tmp/opencode/rng-a.csv /tmp/opencode/rng-spike.csv
# Expected: 軌跡 CSV は差分なし（プロセスノイズは GPS 構成に依存しない）
# GPS CSV は spike 分だけ異なるが、gaussian 成分の描画位置は変わらない
```

- [ ] **Step 4: コミットする**

コード変更があれば所有タスクの規約でコミット。なければスキップ。

---

## 完了条件

- `ctest --preset debug` と `ctest --preset release` が全パス
- Task 4 Step 2・3 の E2E が期待どおり（同一シード再現性・構成非依存性）
- `create_noise_model` の重複 type 拒否テストが green
- 新規ファイルのホワイトリスト `.gitignore` 追記が完了している（`git status` に未追跡のソースがない）