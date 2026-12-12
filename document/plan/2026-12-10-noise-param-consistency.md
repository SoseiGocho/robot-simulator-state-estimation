# ノイズパラメータ整合性チェック 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** ノイズパラメータと types の整合性ルールを唯一の共有関数に切り出し、JSON parse 経路と CLI オーバーライド経路の両方に適用して、CLI 経由の無意味なパラメータ指定が黙って通らないようにする。

**Architecture:** `parse_noise` にインラインで書かれている 4 つのルール（sigma↔gaussian、range↔uniform、spike_probability↔spike、spike_sigma↔spike）をパブリック関数 `check_noise_param_consistency(NoiseConfig, NoiseParamGivens, error&)` に抽出し、`parse_noise` はそれを呼ぶように変更する（挙動・エラーメッセージは不変）。`main.cpp` では CLI オーバーライドのマージ後・`validate_experiment_config` の前に、`std::optional` 群から `NoiseParamGivens` を作って同じ関数を呼ぶ。

**Tech Stack:** C++20, CMake (preset), nlohmann/json, GoogleTest

**Spec:** なし。設計決定とその意図は本計画の「設計決定と意図」節に記録（決定 1 は 2026-12-10 の会話でユーザー確認済み。それ以外は計画者の決定であり、実行者は同節から判断の根拠を復元すること）。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。本計画は既存ファイルの修正のみで新規ソースファイルはない。ただし本計画文書自体が `document/plan/` の新規ファイルなので、`document/plan/.gitignore` に `!/2026-12-10-noise-param-consistency.md` を追加する（文書作成時に実施済み）
- 新規テスト実行ファイルは作らない（既存 `test_config` の拡張）。`test/CMakeLists.txt` と `test/.gitignore` の変更は不要
- `parse_noise` のエラーメッセージと挙動は変更しない。既存テスト `MismatchedNoiseParamsRejected`（test_config.cpp:274）と `SpikeParamsRequireSpikeType`（test_config.cpp:311）がリファクタリングのガード
- コミットメッセージはリポジトリ慣習の `[add] / [fix] / [update] ...` に従う（TEMPLATE の `feat:` は採用しない）

## 設計決定と意図

### 1. 唯一の信頼できる判断元（ユーザー決定）

整合性ルールは `check_noise_param_consistency` の 1 関数のみに実装する。`parse_noise`（JSON 経路）も `main.cpp`（CLI 経路）もこれを呼ぶ。エラーメッセージも共有する（`"field '<param>' requires '<type>' in 'types'"`）。ユーザーが 2026-12-10 の会話で「`parse_noise` の既存チェックも同じ関数にリファクタリングして、唯一の信頼できる判断元になるようにしたい」と明示的に指示。

### 2. チェックの範囲: CLI で明示指定されたパラメータのみ（計画者の決定）

CLI 経路は「CLI フラグで明示指定されたパラメータ」だけを最終的な `types` に対して検査する。JSON で指定されたパラメータは parse 時の管轄のまま。理由:

- JSON 内の整合性は parse 時に既に強制されている（既存挙動。本計画は変更しない）。
- 「JSON パラメータ + CLI で types 変更」の混合ケースまで塞ぐには JSON の来歴（provenance）を parse API 越しに運ぶ必要があり、変更が大きく利点が小さい。
- 重要な理由: 混合ケースはバグではなく正当なワークフローである。「`--gps-noise-type` でノイズタイプを一時的に無効化」（例: spike をオフにする）を厳密チェックで塞ぐと、このワークフローが壊れる。残る挙動（CLI で types を変えたとき JSON 側のスパイクパラメータが黙って無視される）は仕様として受け入れる（→ Out of Scope 1）。

### 3. givens の表現: bool の構造体（計画者の決定）

`NoiseParamGivens { sigma, range, spike_probability, spike_sigma }`、すべて既定 false。フィールド名の `std::set<std::string>` は不採用（型安全。対象は固定の 4 フィールド）。bool 群は `parse_noise` の既存 `*_given` 変数をそのまま反映する。

### 4. チェックの位置: main.cpp のマージ後・validate の前（計画者の決定）

CLI フローは単一のゲートを持つ: 全フラグの解析 → config へのマージ → 整合性チェック → `validate_experiment_config`。フラグの順序は問わない（マージは全解析の後に起きる）。`validate_experiment_config` 自体は変更しない: givens の情報を持たず、素朴な整合性チェックを足すと既定値が他の type と共存する正当な設定（例: 既定 sigma=0.1 と types=["uniform"]）を誤検出するため。

### 5. クリーンアップ: デッド変数 `types_given` の削除（計画者の決定）

`parse_noise` の `types_given`（library/config.cpp:226 宣言、:261 代入）は宣言と代入のみで読まれる箇所がない。リファクタリングの一部として削除する。

## Review Focus

- **CLI エラーメッセージは JSON フィールド名を使う**: ユーザーは `--gps-noise-spike-probability` を渡しているのにエラーは "field 'spike_probability' requires 'spike' in 'types'"。フラグ名とフィールド名の対応は自明（フラグ = `--gps-noise-` + フィールド名）であり、JSON/CLI 経路でメッセージを統一する方が経路別文言より価値が高い → 受け入れる。テストは追加しない。
- **`--gps-noise off` でも不整合ならエラーになる**: チェックは `enabled` を見ない。parse 時の挙動（JSON `{enabled: false, types: ["gaussian"], spike_probability: 0.1}` は今日も拒否される）と一致 → 受け入れる。テストは追加しない。
- **混合ケース（JSON パラメータ + CLI で types 変更）は黙って通る**: 設計決定 2 の通り仕様として受け入れる。Task 2 の手動検証でこのワークフローが引き続き動作すること（exit 0）を確認する。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

## Out of Scope（今回は実装しないこと）

1. **JSON の来歴を parse API 越しに運ぶこと**: 混合ケースの完全カバー（設計決定 2）。必要になったら別途計画を書くこと。
2. **`validate_experiment_config` の変更**: 範囲チェックは現状維持。整合性チェックは追加しない（設計決定 4 の理由）。
3. **エラーメッセージ文言の変更**: 既存のフィールド基準の形式に統一し、経路別の文言は導入しない。
4. **Python ツール（`script/`）の変更**: `run_experiment.py` は types を無検証でパススルーするが、本修正はその挙動に影響しない。

---

### Task 1: 共有整合性チェック関数と `parse_noise` リファクタリング

**Files:**
- Modify: `include/robot_simulator_state_estimation/config.hpp`（`NoiseParamGivens` 構造体と関数宣言を追加）
- Modify: `library/config.cpp`（関数実装、`parse_noise` リファクタリング、`types_given` 削除）
- Test: `test/test_config.cpp`

**Interfaces:**
- Produces:
  - `struct NoiseParamGivens { bool sigma = false; bool range = false; bool spike_probability = false; bool spike_sigma = false; };`（config.hpp）
  - `bool check_noise_param_consistency(const NoiseConfig& config, const NoiseParamGivens& given, std::string& error);`（config.hpp 宣言 / config.cpp 実装）

- [x] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` の `MismatchedNoiseParamsRejected` の直後（test_config.cpp:292 の `}` の後）に新節を追加する:

```cpp
// --- NoiseParamConsistency ---

// The shared consistency check accepts every given parameter whose type is
// listed in types.
TEST(NoiseParamConsistencyTest, AcceptsGivensWithMatchingTypes) {
    rsse::NoiseConfig noise;
    noise.types = {"gaussian", "uniform", "spike"};
    const rsse::NoiseParamGivens given{true, true, true, true};
    std::string error;
    EXPECT_TRUE(rsse::check_noise_param_consistency(noise, given, error)) << error;
}

// Each given parameter is rejected when its type is not listed, with the
// exact parse-time error message (single source of truth).
TEST(NoiseParamConsistencyTest, RejectsMismatchedGivens) {
    rsse::NoiseConfig noise;
    std::string error;

    noise.types = {"gaussian"};
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{true, false, false, false}, error));
    EXPECT_EQ(error, "field 'sigma' requires 'gaussian' in 'types'");

    noise.types = {"uniform"};
    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, true, false, false}, error));
    EXPECT_EQ(error, "field 'range' requires 'uniform' in 'types'");

    noise.types = {"gaussian"};
    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, false, true, false}, error));
    EXPECT_EQ(error, "field 'spike_probability' requires 'spike' in 'types'");

    error.clear();
    EXPECT_FALSE(rsse::check_noise_param_consistency(
        noise, rsse::NoiseParamGivens{false, false, false, true}, error));
    EXPECT_EQ(error, "field 'spike_sigma' requires 'spike' in 'types'");
}

// Parameters that were not explicitly given are ignored even when their type
// is not listed: default values coexist with any types list.
TEST(NoiseParamConsistencyTest, IgnoresUngivenParameters) {
    rsse::NoiseConfig noise;  // defaults: sigma=0.1, range=0.2, spike 0.05/1.0
    noise.types = {"uniform"};
    const rsse::NoiseParamGivens given;  // all false
    std::string error;
    EXPECT_TRUE(rsse::check_noise_param_consistency(noise, given, error)) << error;
}
```

> **実装時の修正（2026-12-10）:** 上記 `RejectsMismatchedGivens` の case 1–2 は、required な型（case 1: sigma に `gaussian`、case 2: range に `uniform`）を `types` に含めたまま拒否を期待しており、テスト自身のコメント「rejected when its type is not listed」と設計決定 1（`parse_noise` と同一ルール）に矛盾していた。実装では case 1 を `types = {"uniform"}`、case 2 を `types = {"gaussian"}` に修正してあり（既存 `MismatchedNoiseParamsRejected` のパターンを反映）、リポジトリのテストが正。共有関数の実装自体は計画通りで不変。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: コンパイルエラー（`check_noise_param_consistency` / `NoiseParamGivens` が未定義シンボル）— valid な RED

- [x] **Step 3: 実装する**

`config.hpp` に追加（`validate_experiment_config` 宣言の後、namespace の閉じ括弧の前）:

```cpp
// Which noise parameters were explicitly provided (by a JSON key or a CLI
// flag). A parameter that was not explicitly given is never checked against
// `types`, so default values coexist with any types list.
struct NoiseParamGivens {
    bool sigma = false;
    bool range = false;
    bool spike_probability = false;
    bool spike_sigma = false;
};

// Single source of truth for the parameter–types consistency rule: a given
// parameter requires its noise type to be listed in `config.types` (sigma →
// gaussian, range → uniform, spike_probability / spike_sigma → spike).
// Returns false and writes a descriptive message to `error` on the first
// violation. Called by the JSON parser and by the CLI after overrides are
// merged; both paths share the error messages.
bool check_noise_param_consistency(const NoiseConfig& config,
                                   const NoiseParamGivens& given,
                                   std::string& error);
```

`library/config.cpp`:
- `check_noise_param_consistency` を実装する。`parse_noise` にインラインで書かれている 4 つのルールと `has_gaussian` / `has_uniform` / `has_spike` の計算（library/config.cpp:280-302）をそのまま移す。エラーメッセージは 1 文字単位で同一にする。
- `parse_noise` をリファクタリングする。library/config.cpp:280-303（インラインチェックブロックと末尾の `return true;`）を次の呼び出しに置き換える:

```cpp
    const NoiseParamGivens given{sigma_given, range_given, spike_probability_given,
                                 spike_sigma_given};
    if (!check_noise_param_consistency(config, given, error)) {
        return false;
    }
    return true;
```

- デッド変数 `types_given` を削除する（library/config.cpp:226 の宣言と :261 の代入）。
- `parse_noise` の関数ヘッダコメント（library/config.cpp:204-209）を、整合性チェックが `check_noise_param_consistency` に委譲される旨に更新する。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（新規 3 テスト + 既存 `MismatchedNoiseParamsRejected` / `SpikeParamsRequireSpikeType` が引き続き合格 = リファクタリングのガード）

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/config.hpp library/config.cpp test/test_config.cpp
git commit -m "[add] Add shared noise parameter consistency check."
```

### Task 2: CLI 経路での整合性チェックの適用

**Files:**
- Modify: `source/main.cpp`（マージ節の終端と validate ブロックの間にチェックを挿入）

**Interfaces:**
- Consumes: `rsse::NoiseParamGivens`、`rsse::check_noise_param_consistency`（Task 1）

CLI に自動テストはない（main.cpp のテスト実行ファイルなし）ため、手動検証する。

- [x] **Step 1: 実装する**

`source/main.cpp` のマージ節の最後のマージ（`opt_gps_output_path`、main.cpp:333-335）の直後・`validate_experiment_config` のブロック（main.cpp:337-343）の直前に、スコープ付きブロックを挿入する:

```cpp
    {
        const rsse::NoiseParamGivens noise_given{opt_gps_noise_sigma.has_value(),
                                                 opt_gps_noise_range.has_value(),
                                                 opt_gps_noise_spike_probability.has_value(),
                                                 opt_gps_noise_spike_sigma.has_value()};
        std::string error;
        if (!rsse::check_noise_param_consistency(config.sensors.gps.noise, noise_given, error)) {
            std::cerr << "Error: " << error << '\n';
            return 1;
        }
    }
```

- [x] **Step 2: ビルドする**

Run: `cmake --build --preset debug --parallel`
Expected: 成功

- [x] **Step 3: 手動検証する**

リポジトリを汚さないよう一時ディレクトリ（例: `/tmp/opencode`）で実行する:

```bash
B=<repo>/build/debug/source/robot_simulator_state_estimation
# 1. CLI の不整合は拒否される（エラーメッセージ + 終了コード 1）
$B --gps-noise-type gaussian --gps-noise-spike-probability 0.1 --out none
# Expected: Error: field 'spike_probability' requires 'spike' in 'types'、exit 1
$B --gps-noise-type uniform --gps-noise-sigma 0.5 --out none
# Expected: Error: field 'sigma' requires 'gaussian' in 'types'、exit 1
# 2. 整合する組み合わせと既定パラメータは誤検出されない（exit 0）
$B --gps-noise-type gaussian+spike --gps-noise-spike-probability 0.1 --out none
$B --gps-noise-type uniform --out none
# 3. 混合ケース（disabling ワークフロー、設計決定 2）: JSON にスパイクあり + CLI で types 変更 → 引き続き exit 0
#    一時 JSON を作成: {"sensors": {"gps": {"noise": {"types": ["gaussian", "spike"],
#       "sigma": 0.1, "spike_probability": 0.1, "spike_sigma": 2.0}}}}
$B --config spike.json --gps-noise-type gaussian --out none
```

- [x] **Step 4: コミットする**

```bash
git add source/main.cpp
git commit -m "[update] Enforce noise parameter consistency for CLI overrides."
```