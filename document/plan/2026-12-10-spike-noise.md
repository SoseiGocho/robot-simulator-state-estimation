# スパイクノイズ 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** GPS 観測ノイズにベルヌーイ・ガウス分布のスパイクノイズを新タイプとして追加する。

**Architecture:** 既存 `NoiseModel` インタフェースを実装する `SpikeNoise` クラス（軸ごと i.i.d.、確率 p で N(0, σ_s²) を加算）を新設し、既存タイプとは `CompositeNoise` で合成する。JSON 設定（`noise.types` + `spike_probability` / `spike_sigma`）・検証・CLI フラグは既存の `sigma` / `range` と同じ規約で拡張する。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** なし。設計決定とその意図は本計画の「設計決定と意図」節に記録してある（各決定は 2026-12-10 の会話でユーザー確認済み）。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。本計画は既存ファイルの修正のみで、`include/` / `library/` / `source/` / `test/` への新規ファイルはない。ただし本計画文書自体が `document/plan/` の新規ファイルなので、`document/plan/.gitignore` に `!/2026-12-10-spike-noise.md` を追加する（文書作成時に実施済み）
- 新規テスト実行ファイルは作らない（既存 `test_noise_model` / `test_config` の拡張）。`test/CMakeLists.txt` と `test/.gitignore` の変更は不要。AGENTS.md のテスト一覧も更新不要（実行ファイルの追加なし）
- `NoiseModel` の契約: 実装は観測に対して状態なし（stateless）で、すべてのランダム性は `rng` から得る
- パラメータが 0 のときノイズモデルは no-op で randomness を消費しない（sigma=0 / range=0 の既存規約を踏襲）

## 設計決定と意図

以下の 4 決定は 2026-12-10 の会話でなされ、すべてユーザー確認済み。実装者が判断を復元できるよう、却下した選択肢と理由も含めて記録する。

### 1. 分布: ベルヌーイ・ガウス（インパルスノイズ）

軸ごと・観測ごとに、確率 p で N(0, σ_s²) を加え、それ以外は 0 を加える。

- ロバスト統計 / Kalman フィルタ研究における外れ値の標準モデル。「非ガウスノイズ下での状態推定器比較」という本リポジトリの目的に対し、ガウス仮定の標準 KF とロバスト推定器の差がはっきり出る設定になる。
- 共分散が p·σ_s²·I で有限であり、`covariance()` インタフェースと相性が良い。`CompositeNoise` 合成でも正しく加算される。
- 振幅が連続なのでパラメータ sweep が滑らか。

却下した代替:

| 代替 | 却下理由 |
|---|---|
| 固定振幅インパルス（確率 p で ±A） | 振幅が離散値で現実性に欠ける。ベルヌーイ・ガウスの特殊例にすぎない |
| Student's t | 「スパイク」ではなく連続的な重尾。ν≤2 だと共分散が無限大になり `covariance()` 契約を破綻させる |
| ガウス混合 | ベルヌーイ・ガウスと本質的に同一。背景ガウス成分は `types: ["gaussian", "spike"]` の合成でカバー済みのため冗長 |

### 2. 幾何: 軸ごと独立

各軸が独立に確率 p でスパイクする。既存 `GaussianNoise` / `UniformNoise` の per-axis な等方性設計との一貫性を優先し、実装を単純に保つ。

トレードオフ（明示的に受容）: 両軸同時にスパイクする確率は p² になる。物理的には「方向ランダム・振幅 N(0, σ_s²) の 2D ベクトルイベント」（GPS の位置ジャンプ）により忠実だが、一貫性・単純さを優先して不採用（→ Out of Scope 2）。

### 3. パラメータ名: フラットな `spike_probability` + `spike_sigma`

- 既存スキーマはフラット（`sigma` / `range`）なのでこれを維持。接頭辞で属を明確にする。ネストオブジェクトはスキーマ再構成になるため不採用。
- `spike_probability` (p): 軸 1 本・観測 1 回あたりのスパイク発生確率、[0, 1]。既定 0.05（暫定案）。
- `spike_sigma` (σ_s): スパイク振幅の標準偏差 [m]、≥ 0。既定 1.0（暫定案。背景ガウスの既定 sigma=0.1 に対して 10 倍の規模）。
- 既定値は `types` に `"spike"` があるときのみ効く（既定 types は `["gaussian"]` なので通常は不活性）。
- CLI: `--gps-noise-spike-probability` / `--gps-noise-spike-sigma`。

### 4. バーストは v1 に含めない

実際の GPS マルチパスは数観測連続で外れ値が出ることがあるが、マルコフ鎖的な再現には `NoiseModel` に状態を持たせる必要があり、「観測に対して stateless」という契約への大きな設計変更になる。v1 は i.i.d. のままとし、バーストは将来拡張に切り出す（→ Out of Scope 1）。

### 挙動仕様（契約）

- `SpikeNoise(probability, sigma)`: probability が [0, 1] にない、または sigma が負のとき `std::invalid_argument`（NaN も `!(x >= 0.0)` パターンで拒否、既存モデルと同じ）。
- `apply()`: p=0 または σ_s=0 → clean をそのまま返し randomness を消費しない。それ以外は軸ごとに: コイン（Bernoulli(p)) が当たったら N(0, σ_s²) を加算。
- `covariance()`: p·σ_s²·I を返す（ノイズの真の 2 次モーメント）。注意: 推定器がこれを R として使うとガウス性を仮定することになり、実際の重尾ノイズとの不一致こそが推定器比較実験の要点になる。
- 設定検証: p は有限かつ [0, 1]、σ_s は有限かつ ≥ 0（`validate_experiment_config` でチェック）。両パラメータは `types` に `"spike"` があるときだけ意味を持つ（parse 時チェック、sigma/range と同じルール）。

## Review Focus

- **CLI オーバーライドは parse 時のパラメータ–types 整合性チェックを迂回する**: 現行フローは parse → CLI マージ → validate であり、`validate_experiment_config` は「sigma は types に gaussian が必要」を検査しない（spike も同様）。そのため `--gps-noise-type gaussian --gps-noise-spike-probability 0.1` がエラーにならず黙って無視される。これは sigma/range に既に存在する**既存の穴**であり、塞ぐと既存ユーザーの検証挙動が変わるため本計画では明示的に先送りする（テストは追加しない）。詳細は Out of Scope 4。
- **極端な σ_s（例 1e200）での `covariance()` の σ_s² オーバーフロー（inf）**: `validate_experiment_config` はパラメータ自体の有限性のみ検査。`GaussianNoise` / `UniformNoise` と同じ既存規約であり受け入れる（テスト追加なし）。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

## Out of Scope（今回は実装しないこと）

以下は明示的にスコープ外。必要になったら別途計画を書くこと。

1. **バースト的なスパイク（連続外れ値）**: 状態を持つノイズモデル（マルコフ鎖等）が必要で `NoiseModel` の stateless 契約に反する。将来拡張（設計決定 4）。
2. **2D ベクトル・スパイクイベント（方向ランダム）**: per-axis 独立を優先して不採用（設計決定 2）。
3. **その他の重尾分布（Student's t, Cauchy 等）と固定振幅インパルス**: 設計決定 1 の表の理由で不採用。
4. **CLI の整合性チェック穴の修正**: CLI オーバーライド経由のパラメータ–types 不一致が黙って通る問題は sigma/range も含む既存問題（Review Focus 参照）。修正は既存挙動の強化を伴うため先送り。
5. **状態推定器側の変更（R の使い方、ロバスト推定器そのもの）**: 本計画はノイズ生成側のみ。`covariance()` は真の 2 次モーメントを返すだけ。推定器比較は別の将来機能。
6. **Python ツール（`script/`）の変更**: スパイクは gps.csv に大きな値として現れるだけ。専用のプロット・統計解析は追加しない。
7. **GPS 以外のセンサへのスパイクノイズ適用**: `SpikeNoise` と `NoiseConfig` 自体はセンサ非依存だが、現状 GPS のみ実装済みのセンサなので GPS 経路のみ配線する。将来のセンサは同じ `parse_noise` / `NoiseConfig` を再利用できる。

---

### Task 1: `SpikeNoise` クラスとファクトリ統合

**Files:**
- Modify: `include/robot_simulator_state_estimation/type.hpp`（`NoiseConfig` にフィールド追加）
- Modify: `include/robot_simulator_state_estimation/noise_model.hpp`（`SpikeNoise` 追加、`create_noise_model` に `"spike"` 分岐）
- Test: `test/test_noise_model.cpp`

**Interfaces:**
- Produces:
  - `class SpikeNoise final : public NoiseModel` — コンストラクタ `SpikeNoise(double probability, double sigma)`
  - `NoiseConfig` に `double spike_probability = 0.05;` と `double spike_sigma = 1.0;`
  - `create_noise_model` が `types` の `"spike"` を受理する

- [x] **Step 1: 失敗するテストを書く**

`test/test_noise_model.cpp` に `// --- SpikeNoise ---` 節を追加する（既存の Gaussian/Uniform 節と同じスタイル）。

```cpp
// p=0 leaves the observation unchanged and draws no randomness.
TEST(SpikeNoiseTest, ZeroProbabilityReturnsCleanObservation) {
    rsse::SpikeNoise noise(0.0, 2.0);
    std::mt19937 rng_a(kSeed);
    std::mt19937 rng_b(kSeed);
    const rsse::Observation clean{3.5, -2.25};

    const rsse::Observation obs = noise.apply(clean, rng_a);
    EXPECT_DOUBLE_EQ(obs[0], 3.5);
    EXPECT_DOUBLE_EQ(obs[1], -2.25);
    // No randomness was consumed: rng_a still produces the same stream as a
    // fresh rng_b.
    std::normal_distribution<double> dist_a(0.0, 1.0);
    std::normal_distribution<double> dist_b(0.0, 1.0);
    EXPECT_DOUBLE_EQ(dist_a(rng_a), dist_b(rng_b));
}
```

続けて同じスタイルで追加するテスト:

- `ZeroSigmaReturnsCleanObservation` — σ_s=0 でも no-op（randomness 非消費は p=0 のテストで代表させ、こちらは観測不変のみ確認）
- `SameSeedProducesIdenticalSequence` / `DifferentSeedsProduceDifferentObservations` — 既存モデルと同じ
- `SpikeRateMatchesProbability` — p=0.1, N=kSamples で非ゼロ誤差の割合 ≈ p（許容差 0.02）。発火しないサンプルは厳密に 0 を加算する性質を使う
- `SpikedSamplesMatchSigma` — 非ゼロ誤差の標準偏差 ≈ σ_s（相対許容差 0.1）
- `VarianceMatchesTheory` — 全サンプルの分散 ≈ p·σ_s²
- `AllSamplesSpikeWhenProbabilityIsOne` — p=1 なら全サンプルが非ゼロ
- `CovarianceIsProbabilityTimesSigmaSquaredIdentity` — `covariance() == p·σ_s²·I`（kTol）
- `InvalidProbabilityThrows` — -0.1 / 1.5 / NaN で `std::invalid_argument`
- `InvalidSigmaThrows` — -0.1 / NaN で `std::invalid_argument`

ファクトリテスト（既存 `NoiseModelFactoryTest` 節に追加）:

- `SpikeOnlyMatchesSpikeNoise` — types ["spike"] のモデルが同一シードの参照 `SpikeNoise` と一致
- `CombinedGaussianSpikeAppliesInListedOrder` — types ["gaussian", "spike"] が手動順次適用と一致（RNG 消費順序の固定）
- `NegativeSpikeSigmaThrows` — コンポーネントからの伝播

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_noise_model && ctest --preset debug -R test_noise_model`
Expected: コンパイルエラー（`SpikeNoise` 未定義シンボル）— valid な RED

- [x] **Step 3: 実装する**

`type.hpp` の `NoiseConfig` に追加（コメントも更新。既存フィールドのコメントスタイルに合わせる）:

```cpp
    double spike_probability = 0.05;  // per-axis spike probability (spike; in [0, 1])
    double spike_sigma = 1.0;         // spike amplitude std [m] (spike; >= 0)
```

`noise_model.hpp` に `SpikeNoise` を `UniformNoise` と `CompositeNoise` の間に追加する。コンストラクタは既存の `!(x >= 0.0)` パターンで検証（NaN も拒否）。本体:

```cpp
    Observation apply(const Observation& clean, std::mt19937& rng) const override {
        if (p_ == 0.0 || sigma_ == 0.0) {
            return clean;
        }
        std::bernoulli_distribution coin(p_);
        std::normal_distribution<double> dist(0.0, sigma_);
        Observation noisy = clean;
        if (coin(rng)) noisy[0] += dist(rng);
        if (coin(rng)) noisy[1] += dist(rng);
        return noisy;
    }
    // covariance(): return p_ * sigma_ * sigma_ * Eigen::Matrix2d::Identity();
```

`create_noise_model` に分岐を追加: `type == "spike"` → `std::make_unique<SpikeNoise>(config.spike_probability, config.spike_sigma)`。関数の doc comment（未知タイプ・パラメータ検証の説明）も更新する。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_noise_model && ctest --preset debug -R test_noise_model`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/type.hpp include/robot_simulator_state_estimation/noise_model.hpp test/test_noise_model.cpp
git commit -m "[add] Add Bernoulli-Gaussian spike noise model."
```

### Task 2: 設定スキーマ（parse / validate / ドキュメント）

**Files:**
- Modify: `library/config.cpp`（`parse_noise`、`validate_experiment_config`）
- Modify: `include/robot_simulator_state_estimation/config.hpp`（スキーマコメント）
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: `NoiseConfig::spike_probability` / `spike_sigma`（Task 1）
- Produces: JSON キー `sensors.gps.noise.spike_probability` / `spike_sigma` の受理、`types` での `"spike"`

- [x] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` に追加:

```cpp
// Spike noise configuration: types lists "spike" and the parameters are read.
TEST(ExperimentConfigTest, SpikeNoiseConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["gaussian", "spike"],
                       "sigma": 0.1, "spike_probability": 0.1, "spike_sigma": 2.0}}}})",
                    config, error))
        << error;
    EXPECT_EQ(config.sensors.gps.noise.types,
              (std::vector<std::string>{"gaussian", "spike"}));
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.sigma, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.spike_probability, 0.1);
    EXPECT_DOUBLE_EQ(config.sensors.gps.noise.spike_sigma, 2.0);
}

// Spike parameters are rejected when "spike" is not listed in types.
TEST(ExperimentConfigTest, SpikeParamsRequireSpikeType) {
    rsse::ExperimentConfig config;
    std::string error;
    // spike_probability without spike
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["gaussian"], "spike_probability": 0.1}}}})",
        config, error));
    // spike_sigma without spike
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"types": ["uniform"], "spike_sigma": 2.0}}}})",
        config, error));
    // spike_probability with the default types (gaussian only)
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"gps": {"noise": {"spike_probability": 0.1}}}})", config, error));
    // spike alone with both parameters is fine
    EXPECT_TRUE(rsse::parse_experiment_config_json(
                    R"({"sensors": {"gps": {"noise": {"types": ["spike"],
                       "spike_probability": 0.1, "spike_sigma": 2.0}}}})",
                    config, error))
        << error;
}

// Validation: spike_probability must be finite and in [0, 1]; spike_sigma
// must be finite and >= 0. Boundary values 0.0 / 1.0 pass.
TEST(ExperimentConfigTest, SpikeValidation) {
    rsse::ExperimentConfig config;
    std::string error;
    config.sensors.gps.noise.types = {"spike"};
    config.sensors.gps.noise.spike_probability = 0.1;
    config.sensors.gps.noise.spike_sigma = 2.0;
    ASSERT_TRUE(rsse::validate_experiment_config(config, error)) << error;

    config.sensors.gps.noise.spike_probability = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = 1.5;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_probability = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.sensors.gps.noise.spike_probability = 1.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.sensors.gps.noise.spike_probability = 0.1;

    config.sensors.gps.noise.spike_sigma = -0.1;
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_sigma = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.gps.noise.spike_sigma = 0.0;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}
```

既存テストの拡張: `UnknownSensorKeysRejected` に `"spike_prob"`（typo）のケースを 1 行追加し、未知キー拒否が新キー追加後も効いていることを固定する。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: FAIL（新キーは未知キーとして拒否され、`"spike"` は未知ノイズタイプとして拒否される）

- [x] **Step 3: 実装する**

`library/config.cpp` の `parse_noise`:
- `allowed` に `"spike_probability"`, `"spike_sigma"` を追加
- types の許可リストに `"spike"` を追加（`type != "gaussian" && type != "uniform" && type != "spike"` で未知判定）
- 両パラメータを `read_optional_number` で読み、`spike_probability_given` / `spike_sigma_given` を追跡
- 整合性チェック: `has_spike` を計算し、given かつ `!has_spike` なら `"field 'spike_probability' requires 'spike' in 'types'"`（spike_sigma も同形のエラーメッセージ）

`validate_experiment_config`:
- types の許可リストに `"spike"` を追加
- `spike_probability`: 有限かつ `>= 0.0 && <= 1.0` でないなら `"sensors.gps.noise.spike_probability must be in [0, 1]"`
- `spike_sigma`: 有限かつ `>= 0.0` でないなら `"sensors.gps.noise.spike_sigma must be a non-negative finite number"`

`config.hpp` のスキーマコメント: noise 節に 2 キーを追加し、`types` の説明に `"spike"` を記載（既存コメントの書式に合わせる）。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add library/config.cpp include/robot_simulator_state_estimation/config.hpp test/test_config.cpp
git commit -m "[add] Add spike noise keys to experiment config schema."
```

### Task 3: CLI フラグ

**Files:**
- Modify: `source/main.cpp`

**Interfaces:**
- Consumes: `NoiseConfig::spike_probability` / `spike_sigma`（Task 1）、検証（Task 2）
- Produces: CLI フラグ `--gps-noise-spike-probability <val>` / `--gps-noise-spike-sigma <val>`

CLI に自動テストはない（main.cpp のテスト実行ファイルなし）ため、手動検証する。

- [x] **Step 1: 実装する**

既存の `--gps-noise-sigma` / `--gps-noise-range` と同じパターンで:
- `std::optional<double> opt_gps_noise_spike_probability;` / `opt_gps_noise_spike_sigma` を宣言
- 引数解析分岐で `require_value` を使用
- マージ節（sigma/range のマージの直後、`validate_experiment_config` の呼び出しより前）で `config.sensors.gps.noise` に反映
- ヘルプテキスト: 2 フラグの行を追加し、`--gps-noise-type` の説明を `(gaussian, uniform, spike; default gaussian)` に更新

- [x] **Step 2: ビルドする**

Run: `cmake --build --preset debug --parallel`
Expected: 成功

- [x] **Step 3: 手動検証する**

```bash
# スパイクあり: gps.csv の行の約 10% に軌道から大きく外れた値が現れること
./build/debug/robot_simulator_state_estimation \
    --gps-noise-type gaussian+spike --gps-noise-spike-probability 0.1 \
    --gps-noise-spike-sigma 2.0 --duration 5 --out none
# 範囲外の値は検証で拒否され、エラーメッセージと終了コード 1 になること
./build/debug/robot_simulator_state_estimation --gps-noise-spike-probability 1.5 --out none
```

- [x] **Step 4: コミットする**

```bash
git add source/main.cpp
git commit -m "[add] Add CLI flags for spike noise."
```
