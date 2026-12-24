# step()/reset() インタラクティブ API 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。
> レビュー委譲は AGENTS.md の慣行（タスク毎 = explorer、ブランチ全体 = oracle）を適用し、Task 1 から並行して進める。

**Goal:** `ExperimentRunner` に `reset(config)` / `step(control)` を後方互換で追加し、WebUI が 1 歩ずつ駆動・毎フレーム描画しつつ後から metrics を計算できるようにする。`run()`（バッチ・固定 control）のシグネチャと出力は一切変えない。

**Architecture:** 既存 `ExperimentRunner` を拡張する（Approach A）。コンストラクタの部品構築を非公開 `initialize(config)` へ切り出し、ループ本体（predict→sim.step→記録→観測→update→encoder→推定記録）を非公開 `advance(control)` へ切り出す。`run()` と `reset()`/`step()` の両方がこれらを共有するため、ループ論理の divergence が起きない。`reset(config)` は t=0 の `StepFrame` を返し、`step(control)` は 1 dt 進めて `StepFrame`（終端で `nullopt`）を返す。

**Tech Stack:** C++20（header-only の `experiment_runner.hpp`）、CMake preset（debug/release）、Eigen3、nlohmann/json、GoogleTest。

**Spec:** なし。本計画の「設計決定と意図」節が 2026-12-23 に確定した設計文書（`document/design/2026-12-23-step-reset-api.md`・本計画作成時に削除）の決定 1〜8 と Approach を情報損失なく引き継ぐ。spec 無しの判断は暫定扱いとし、実行時の ledger に残すこと。

背景: 2026-12-13 の experiment-runner 計画は `step()`/`reset()` を「将来の WebUI 用」として明示的に先送りしていた（同計画の設計決定 2、Out of Scope 2「step()/reset() インタラクティブ API」、Out of Scope 6「runner の再実行可能性」）。本計画はそれを後方互換で実装する。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）。
- CMake 3.21 以上。必ず preset（`cmake --preset debug` / `cmake --build --preset debug --parallel` / `ctest --preset debug`）を使う。`CMAKE_BUILD_TYPE` を手動指定しない。
- サブモジュール（Eigen3 / nlohmann_json / GoogleTest）は `third_party/` 配下。新規クローン後は `git submodule update --init` 必須。
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。本計画は既存ファイルの修正のみで新規ソースファイルを作らないため、ソース側の `.gitignore` 変更は不要（計画ファイル自体の whitelisted 追加は本計画の作成時に済ませる）。
- テストは GoogleTest（`TEST()` マクロ、`GTest::gtest_main` をリンク）。`add_test` は実行ファイル 1 つにつき 1 件の既存形式を維持。
- コミットメッセージは `[接頭辞] 英文の説明.` 形式（`[add]` / `[fix]` / `[update]` / `[remove]`、動詞原形、末尾ピリオド）。Conventional Commits は使わない。
- **`run()` の出力を一切変えてはならない**（`test_experiment_runner` と CLI が依存）。回帰は既存テスト＋リファクタリング前後の CSV diff で確認する（Task 2）。
- `experiment_runner.hpp` は header-only（`Simulator`/`NoisySimulator`/両フィルタと同じ流儀）。
- 単一スレッド前提（runner は mutable 状態・ロックなし）。
- 状態は `(x, y, theta)`、control は `(v, ω)`、観測は `(x, y)`（`type.hpp` の `State`/`Control`/`Observation`）。

## Review Focus

どのタスクのテストにも単独ではカバーされない、ソフトウェアを使う人にとって噛みつきやすい入力クラス・失敗モード。各行は所有タスクのテストでカバーする。

- `run()` の回帰：リファクタリング（Task 2）後も既存 runner テスト 15 件の全アサーション（軌道点・観測・推定値の厳密一致）が通ること（Task 2）。
- reset の決定性：同一 config で `reset()` ＋ `step()` 列してもとの `run()` と同一結果になること（Task 4・5）。
- `reset()` が返す t=0 フレームの正確性：初期状態・t=0 観測（GPS/encoder）の反映（Task 3）。
- 終端後の `step()`：bounded は `nullopt`、unbounded は無限供給（Task 4）。
- `duration` 未指定（`nullopt`）時の `run()` の guarded エラー（Task 1）。
- オドメトリ融合 有効／無効での estimator 予測 control の分岐（指令 vs 実測）（Task 5）。
- 別 config での `reset()` 後、新シナリオが正しく立ち上がるか（RNG 再シード・部品再構築）（Task 3）。
- 時変 control：step ごとの異なる control が軌跡に反映されるか（Task 4）。

## 設計決定と意図

以下は 2026-12-23 の会話で確定した決定（設計文書から引き継ぎ）。各決定に「却下した代替」と理由を記する（実装者が判断を復元できるよう）。

### Approach（検討した方法）

- **A. `ExperimentRunner` 拡張＋共有ヘルパ（採用）:** 既存クラスに `step`/`reset` を追加。ループ本体を非公開 `advance(control)` へ、コンストラクタの初期化を非公開 `initialize(config)` へ切り出し、`run()`/`step()`/`reset()` で共有。Tradeoff: 初期化とループを一貫できるが、コンストラクタのリストラクチャリングが必要（局所且つ `run()` の挙動は保存）。採用理由: 単一の実装源・クラス数増殖しない・ユーザー確認済み。
- **B. 新規型（`SimSession` 等）が部品を内包（却下）:** ループ本体が二重化し divergence リスク・所有権の重複。
- **C. `run()` を step 基底に作り変える（却下）:** `run()` の tested 出力を変えるリスク。backward-compat 違反。

### 決定 1. エントリポイント分離: `run()` はバッチ・固定 control のまま

WebUI 用のリアルタイム外部供給 control は `step(control)` ベースの別エントリポイント。両エントリポイントは共有 `advance()` を使うため divergence しない。却下した代替: `run()` に外部 control をねじ込む（CLI バッチを複雑化するだけ）。

### 決定 2. `reset(config)` は UI 側現行 config を受け取る

`reset()` は無引数ではなく、UI が reset 時点で保持する config を常に受け取る。同一 config → 同一結果（決定性は `config.seed` からの再シードで保証）。別 config → 新シナリオ（RNG 再シード、simulator/estimator 再構築、odometry 状態・警告のクリア）。リプレイは別物（record-replay 構造・Python 側でも可・control 入力ログが必要）で、C++ の `reset()` にリプレイの責任を持たせない。却下した代替: 無引数 `reset()`（リプレイ専用）。UI 側 reset と C++ 側 reset の混同を招く。ユーザー明確否定。

### 決定 3. control model は B 対応（時変・per-step 外部供給）

`step(control)` が per-step の指令 control を受け取る。固定 control も「毎回同じ control を渡す」特殊例。指令 vs 実測: 指令 control（step 引数）は `simulator_->step()` を駆動する。estimator の予測 control はオドメトリ融合有効時は実測オドメトリ（`odometry_control_`）、無効時は指令 control。すなわち「step に control を渡しても、融合有効時は estimator の予測には使われない」。これは WebUI のフィードバックループとしてドキュメント／コメントで明示する（API 変更不要。WebUI が実測オドメトリ control を別表示する場合のみ getter が必要になる可能性あり・WebUI 機能の判断に委ねる）。却下した代替: 固定 control 前提で設計し後から時変化（シグネチャと control model の手戻り）。

### 決定 4. control 検証は入力境界（C++ コアが権威）

不正な control 値は C++ コア側で弾く。責務分離として `step()` は物理進歩に専念し、検証は入力境界（値構築・セッター側）で完結させる。直接入力はインターフェースの validation 側でクランプ。権威ある検証は C++ コアに置く（コアは外部入力を信頼しない）。Python/UI 層の検証はユーザー向けエラー表示を目的とした二重化。既存の config 検証（未知キー拒否・範囲チェック）と同じ流儀で整合。**本計画の範囲では `step()`/`reset()` に control 検証を追加しない**（UI の責務）。`reset(config)` は不正 config に対し部品コンストラクタ（`ObservationSchedule`/`Odometry` が `std::invalid_argument`）が自然に投げるため、追加の明示検証は不要。却下した代替: `step()` 内部で検証（物理進歩と検証が混ざり責務が曖昧）。

### 決定 5. `step()` の戻り値と履歴蓄積

`step()` は `StepFrame` 構造体を返す: `time` / 真状態 / 推定値 / optional 共分散（推定器有効時）/ optional な GPS・encoder 観測（該当 step のみ）。同時に runner は軌跡・推定値を蓄積し、末尾で `ExperimentResult`（metrics 用）を取り得る形にする。理由: リアルタイム描画（毎フレーム StepFrame）と事後 metrics（蓄積 ExperimentResult）の両立。`StateEstimator::covariance()` は既に公開済みなので不確実性可視化に使える。

### 決定 6. t=0 は `reset()` がフレームを返す（`begin()` 不要）

`t=0` 初期化（初期軌跡点・推定値の記録、schedule 確認、t=0 観測→update）は `reset(config)` に畳み込む。`reset(config)` が t=0 の `StepFrame` を返すので、WebUI は reset 直後に初期状態を描画できる。明示的な `begin()` は設けない。API 形: `StepFrame reset(const ExperimentConfig&)` と `std::optional<StepFrame> step(const Control&)` の 2 メソッド。理由: `step()` は「control を適用して 1 dt 進める」操作であり、t=0 は control が伴わない初期状態。却下した代替: (a) void `reset()`＋別 `begin()` の 3 段モデル。(b) `current_state()` getter での t=0 露出（reset が既にフレームを返すので冗長）。

### 決定 7. 終端: `duration` をオプショナル化

`SimulationConfig.duration` をオプショナルにする。有（bounded）: `n_steps = lround(duration/dt)`、`step()` は終端で `nullopt`（done 信号）。無（unbounded）: `step()` は `nullopt` を返さず無限にフレームを供給、WebUI はユーザーの明示停止で止める。`run()` は bounded を要求: `duration` 未指定なら `run()` はエラー。既存 config は既定 `duration` を持つため backward-compat。影響: config スキーマ・`validate_experiment_config`（`duration` は「有れば正、無れば unbounded」）の変更。却下した代替: (a) 固定 duration のみ。(b) 巨大 duration による疑似 unbounded（ハック）。(c) 別インタラクティブ型（Approach B で却下済み）。

### 決定 8. リアルタイム速度は wall-clock アクムミュレータで実現（WebUI 責務）

C++ `step()` は常に 1 dt 進める固定時間歩進。wall-clock との同期は WebUI が担う（実経過時間を蓄積し、蓄積 ≥ `dt` のたびに `step()` を呼ぶ固定時間歩進ゲームループ）。非推奨: `step(u, wall_dt)` のように wall-clock を C++ へ渡す案（決定性・リプレイを壊す）。フレームドロップ対策: WebUI はアクムミュレータに上限を設ける（spiral of death 防止・WebUI 実装の責務）。

### builder 判断（本計画で確定）

設計文書が「実装計画で確定」とした項目の決定。

1. **`StepFrame` のフィールドと型**（`experiment_runner.hpp` に定義、`ExperimentResult` の隣）:
   ```cpp
   struct StepFrame {
       double time = 0.0;
       State true_state = State::Zero();
       // 推定ブロック: 推定器有効時のみ値を持つ（無効時はBoth nullopt）。
       std::optional<State> estimate;
       std::optional<Eigen::Matrix3d> covariance;  // StateEstimator::covariance() の型
       // 該当 step で観測されたセンサー値のみ（無ければ nullopt）。
       std::optional<Observation> gps_observation;
       std::optional<Observation> encoder_ticks;
   };
   ```
   設計文書の「推定値 / optional 共分散」は推定器無効時の `estimate` の意味が未定だったため、builder 判断で `estimate` も `covariance` も推定器有効時のみ値を持つ optional に統一する（一貫した「推定ブロック在否」のシグナル）。共分散の型は `StateEstimator::covariance()` が返す `Eigen::Matrix3d`（3×3・状態 x,y,theta 全体）に合わせる。

2. **`duration` オプショナル化の実現**: `SimulationConfig.duration` を `std::optional<double> duration = 10.0;` に変更（**既定値 10.0 を維持**）。これにより「既存 config は既定 duration を持つため backward-compat」（決定 7）が文字どおり成立し、CLI・`test_config` の EmptyObject テスト・既定構築 `ExperimentConfig{}` の `run()` が無変更で動く。JSON スキーマでは `"duration"` キー不在 → 既定 10.0（`read_optional_number` の temporary＋`contains` パターン、`r_x`/`r_y` と同流儀・config.cpp L451-456）。**unbounded（`nullopt`）はプログラムから明示設定する場合のみ**（WebUI が `config.simulation.duration = std::nullopt`）。JSON では unbounded を表現できない（不在は 10.0）——これは許容する制限（YAGNI・将来必要なら別表現を追加）。`validate_experiment_config`: duration を有限性配列（values[]/names[]）から外し、`has_value()` の下で「有限かつ正」チェック（`r_x` パターン L646）。`nullopt` は有効（unbounded）。`run()`: `duration` が `nullopt` なら `std::invalid_argument` を投げる（guarded エラー・決定 7）。却下した代替: 既定 `nullopt`（既定構築 config の `run()` が壊れ、CLI 事前既定とテスト変更が必要になるため backward-compat 上不採用）。

3. **`reset()` における `RngStreams` の再シード機構**: メンブを `std::optional` でラップし（下記 4）、`initialize(config)` 内で `rng_streams_.emplace(config.simulation.seed)` とする（fresh 再構築）。`RngStreams` はコピー／ムーブ可能（`master_seed_`＋遅延生成 `std::map`）でデフォルト構築のみ不可なので、optional ラップが最小変更。`NoisySimulator` は `RngStreams*`（非所有）を保持するため、**再構築順序は「依存側を破棄 → 依存元を再構築」**: まず `estimator_`/`odometry_`/`simulator_` を `.reset()`（古い `NoisySimulator` の dangling ポインタを即時解消）、次に `rng_streams_.emplace(seed)`、その後 `simulator_.emplace(..., *rng_streams_, ...)`。これにより参照整合（simulator の rng ポインタは常に現行の rng_streams_ を指す）と所有権（rng_streams_ は runner が単一所有）が保たれる。却下した代替: `RngStreams` に reset メソッド追加（内部 `std::map` のクリア＋master_seed 再設定が必要で、optional ラップより変更大）。

4. **コンストラクタと `reset()`/`initialize()` の関係**: コンストラクタは `config_` を保存するのみ（`explicit ExperimentRunner(const ExperimentConfig& config) : config_(config) {}`）とし、部品構築を `initialize(config)` へ移す。`run()` と `reset(config)` の両方が `initialize()` を呼ぶ（設計どおり共有）。これによりコンストラクタは t=0 を構築せずフレームを返せない問題が消え、WebUI は `reset(config)` で開始する（t=0 フレーム返却・決定 6）。`initialize()` が全メンバを再構築するため、再構築対象の非デフォルト構築可能メンバ（`RngStreams`/`EncoderSensor`/`NoisySimulator`）は `std::optional` でラップする（`rng_streams_`→`std::optional<RngStreams>`、`encoder_`→`std::optional<EncoderSensor>`、`simulator_`→`std::optional<NoisySimulator>`）。使用箇所は `*rng_streams_` / `encoder_->observe(...)` / `simulator_->state()` 等になる（既存 run() 内の参照はすべて this 置換）。メンバ宣言順序（`rng_streams_` を `simulator_` より前）とコメントは維持。

5. **検証関数の位置・シグネチャ**: 変更なし。`validate_experiment_config(const ExperimentConfig&, std::string&)`（config.hpp L198）が config の権威検証。CLI は `run()` 前にこれを呼ぶ（main.cpp L638）。`step()`/`reset()` は検証を追加しない（決定 4・UI 責務）。control 検証関数は本計画では新設しない。

6. **`advance()` のシグネチャ**: 設計文書は `advance(control, dt)` と書いたが、`dt` は常に `config_.simulation.dt`（固定時間歩進・決定 8）なので `advance(const Control& control)` とし、dt は内部で `config_.simulation.dt` を読む。`advance()` は `StepFrame` を返し、`run()` はそれを無視する（`run()` は蓄積のみ必要）。`t` は加算でなく `step_count_ * dt` で計算し、既存 `run()` の `k * dt` と厳密一致させる（浮動小数の回帰防止）。

7. **蓄積と metrics 取得**: 蓄積（軌跡・観測・encoder・推定）をメンバベクタ（`trajectory_`/`observations_`/`encoder_observations_`/`estimates_`）へ移し、`advance()`/`record_initial_state()` が追記する。`run()` は末尾で `ExperimentResult`（＋`warnings_`）を組み立てて返す。step ベース利用後の metrics 取り出し用に公開 `ExperimentResult result() const` を追加する（決定 5「末尾で ExperimentResult を取り得る」）。`initialize()` は蓄積をクリアするため、`run()`/`reset()` は常にfresh に始まる。

8. **`step()` の初期化ガード**: `reset()`（または `run()`）前に `step()` を呼ぶと空 optional を参照し UB になるため、`step()` 冒頭で `if (!simulator_.has_value()) throw std::logic_error("step() requires reset() first");`。`result()` は未初期化でも空ベクタを返すだけ（安全・ガード不要）。

---

## Out of Scope（今回は実装しないこと）

設計文書の Non-goals／Anti-goals を引き継ぐ（実装時のスコープクリープ防止）。

- WebUI 本体の実装（別フェーズ）。
- Python バインディング（pybind11・別フェーズ。ロードマップ上の次マイルストーン）。
- record-replay（別構造。Python 側でも可。control 入力ログが必要。C++ の `reset()` はリプレイの責任を持たない——決定 2）。
- 制御 UI 自体（スライダー／ゲームパッド／直接入力。WebUI の責務。入力境界での検証も Decision 4 の責務分離どおり UI 側）。
- wall-clock アクムミュレータ（WebUI の責務——決定 8。C++ は固定時間歩進のみ）。
- `run()` の既存バッチ挙動・出力の変更（`duration` 未指定時の guarded エラー追加のみ——決定 7）。
- **Anti-goals:** ループ論理の二重化（共有 `advance()` で防止）。reset を「リプレイ専用」と位置づけること（決定 2）。A-first のバージョン分け（決定 3）。

### Task 1: `duration` のオプショナル化（config スキーマ＋検証＋`run()` ガード）

**Files:**
- Modify: `include/robot_simulator_state_estimation/type.hpp` — `SimulationConfig::duration` → `std::optional<double>`（既定値 10.0 を維持）
- Modify: `library/config.cpp` — `parse_simulator`（L134）、`validate_experiment_config`（L562-584）
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp` — `run()` の deref＋ガード（L146-147）
- Test: `test/test_config.cpp` — 新規テスト＋L34/L51 の deref 修正
- Test: `test/test_experiment_runner.cpp` — L363-364 の deref 修正＋新規ガードテスト

**Interfaces:**
- Produces: `std::optional<double> SimulationConfig::duration`。既定 10.0（backward-compat）。`nullopt` = unbounded でプログラムからの明示設定のみ（JSON では不在＝10.0 のため unbounded を表現できない——許容する制限、builder 決定 2）。`run()` は `duration == nullopt` で `std::invalid_argument` を投げる。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` に追加:
```cpp
// nullopt（unbounded）は検証を通る。
TEST(ExperimentConfigTest, UnboundedDurationValidates) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    std::string error;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}
```

`test/test_experiment_runner.cpp` に追加:
```cpp
// run() は bounded を要求する: duration 未設定なら投げる。
TEST(ExperimentRunnerTest, RunThrowsWhenDurationUnset) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    rsse::ExperimentRunner runner(config);
    EXPECT_THROW(runner.run(), std::invalid_argument);
}
```

機械的な修正（同タスクに含む）: `test_config.cpp` L34/L51 の `EXPECT_EQ(config.simulation.duration, ...)` を `*config.simulation.duration` に、`test_experiment_runner.cpp` L364 の `config.simulation.duration / config.simulation.dt` を `*config.simulation.duration / config.simulation.dt` に。L183-185 の検証テスト（`-1.0` 代入）は double→optional の代入が合法なため無変更で有効。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: コンパイルエラー（`std::nullopt` を `double` に代入できない）——C++ では valid な RED。

- [ ] **Step 3: 実装する**

1. `type.hpp`: `std::optional<double> duration = 10.0;` に変更し、1 行コメント（`nullopt` = unbounded・プログラム設定専用、WebUI が `config.simulation.duration = std::nullopt` で設定）。
2. `config.cpp` `parse_simulator`: r_x パターン（L451-456）に倣う——一時 `double duration_value` を `read_optional_number` で読み、`if (sim.contains("duration")) { config.simulation.duration = duration_value; }`。
3. `config.cpp` `validate_experiment_config`: duration を有限性配列 values[]/names[]（L562-569）から外し、L581-584 を既存エラーメッセージを保存する条件付きチェックに置換:
```cpp
if (config.simulation.duration.has_value()) {
    if (!std::isfinite(*config.simulation.duration)) {
        error = "simulator.duration must be a finite number";
        return false;
    }
    if (!(*config.simulation.duration > 0.0)) {
        error = "simulator.duration must be positive";
        return false;
    }
}
```
4. `experiment_runner.hpp` `run()` 冒頭にガード＋deref:
```cpp
if (!config_.simulation.duration.has_value()) {
    throw std::invalid_argument(
        "run() requires a bounded simulation: set simulation.duration");
}
const long n_steps = static_cast<long>(
    std::lround(*config_.simulation.duration / config_.simulation.dt));
```
5. CLI（`source/main.cpp` L492 `config.simulation.duration = *opt_duration;`）は double→optional の代入が合法なため無変更。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（既存テストすべて無変更で通過——`EmptyObjectUsesDefaults` の既定 10.0 アサーション含む）。

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/type.hpp library/config.cpp \
    include/robot_simulator_state_estimation/experiment_runner.hpp \
    test/test_config.cpp test/test_experiment_runner.cpp
git commit -m "[update] Make simulation duration optional for unbounded interactive runs."
```

### Task 2: `ExperimentRunner` の `initialize()`/`advance()` 切り出し（純リファクタリング）

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`（この 1 ファイルのみ）

**Interfaces:**
- Consumes: Task 1 の `std::optional<double> duration`。
- Produces: 非公開 `void initialize(const ExperimentConfig&)`、非公開 `void advance(const Control&)`、非公開 `Observation compute_observation()`、非公開 `void record_encoder_observation(double time)`、メンバ蓄積 `trajectory_`/`observations_`/`encoder_observations_`/`estimates_`、`std::size_t step_count_ = 0`。`run()` のシグネチャ・出力は不変。

本タスクは新規テストなしの純リファクタリング: 既存 runner テスト 15 件＋config テスト 48 件が回帰ネットであり、挙動はビット単位で不変でなければならない。

- [ ] **Step 1: ベースライン確認**

Run: `ctest --preset debug`
Expected: 全 PASS（リファクタリング前の緑を記録）。

補助（設計文書の制約「リファクタリング前後の CSV diff で確認」）: リファクタリング前に CLI で既存設定の実験を 1 回実行し、出力 CSV（`output.csv` 等）を退避しておく。Step 3 で同一実行して diff が空であることを確認する（15 テストの厳密アサーションが主ネット、CSV diff は補強）。

- [ ] **Step 2: リファクタリングする**（テストファイルは変更しない）

1. **メンバ → optional 化**: `RngStreams rng_streams_` → `std::optional<RngStreams>`（`simulator_` より前の宣言順序と既存コメント L226-229 を維持）、`EncoderSensor encoder_` → `std::optional<EncoderSensor>`、`NoisySimulator simulator_` → `std::optional<NoisySimulator>`（いずれもデフォルト構築不可・builder 決定 4）。使用箇所は `*rng_streams_` / `encoder_->observe(...)` / `simulator_->state()` / `simulator_->step(...)` に更新。
2. **コンストラクタ**は `explicit ExperimentRunner(const ExperimentConfig& config) : config_(config) {}` のみ（部品構築移転）。
3. **非公開 `initialize(const ExperimentConfig& config)` を新設**:
   - 先頭で `config_ = config;`（別 config の `reset()` でも dt 等が新値になる。builder 決定 4）。
   - クリア: 蓄積ベクタ 4 種、`warnings_`、`step_count_ = 0`、`last_encoder_time_.reset()`、`odometry_control_ = Control::Zero()`。
   - 依存順序の破棄（`NoisySimulator` は `RngStreams` の非所有ポインタを保持するため・builder 決定 3）: まず `estimator_.reset()` / `odometry_.reset()` / `simulator_.reset()`、次に `rng_streams_.emplace(config.simulation.seed)`、その後 `gps_noise_` / `gps_schedule_` / `encoder_.emplace(config.robot)` / `encoder_schedule_` / `simulator_.emplace(config.simulation, config.initial_state, ..., *rng_streams_, ...)` / `odometry_` / `estimator_`（R 導出と警告を含む既存コンストラクタ本体 L105-133 をそのまま移設）。
   - reserve: duration が有れば `trajectory_.reserve(n_steps + 1)`、推定器有効時 `estimates_.reserve(n_steps + 1)`（既存 run() の reserve に追従。unbounded は resrve せず amortized 増殖）。
   - t=0 記録: 既存 L165-194 をそのまま移設（軌跡点 `{0.0, state}`、due 時 GPS 観測→estimator update、due 時 encoder サンプル、初期推定値）。`ObservationSchedule::due(0.0)` は常に true（「time 0 is always due」・observation_schedule.hpp L12）なので、センサー有効時は t=0 に必ず記録される。
4. **ラムダ抽出**: `compute_observation`（L157-163）と `record_encoder_observation`（L177-188）を非公開メンバ関数化（ロジックは同一）。
5. **非公開 `advance(const Control& control)` を新設**: ループ本体 L195-219 を移設——`estimator_->predict(odometry_ ? odometry_control_ : control, config_.simulation.dt)`（固定 `config_.control` を引数 `control` に置換。融合分岐は決定 3 のまま）、`simulator_->step(control)`、`++step_count_`、`const double time = static_cast<double>(step_count_) * config_.simulation.dt`（既存 `k * dt` と厳密一致・builder 決定 6）、軌跡/GPS/encoder/推定をメンバ蓄積へ追記。
6. **`run()` を書き換え**: duration ガード（Task 1）→ `initialize(config_)` → `for (long k = 0; k < n_steps; ++k) { advance(config_.control); }` → メンバ蓄積＋`warnings_` から `ExperimentResult` を組み立てて返す。
7. **クラスコメント更新**: L61-63 の「`run()` is intended for a single execution per runner」を「`initialize()` が状態をリセットするため再実行可能」に置換。step()/reset() 先送り記述は Task 4 まで残す。

- [ ] **Step 3: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS——既存アサーション（軌跡点・観測・推定値の厳密一致）がテスト 1 行変えないで全て通過。失敗した場合はリファクタリングが挙動を変えた証拠なので原因を究明してから進める。

- [ ] **Step 4: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp
git commit -m "[update] Extract initialize() and advance() from ExperimentRunner for shared reuse."
```

### Task 3: `StepFrame` ＋ `reset(config)` ＋ `result()`

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp` — `StepFrame` 構造体（`ExperimentResult` の隣）、`initialize()` の戻り値 `StepFrame` 化、公開 `reset()` / `result()`
- Test: `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: Task 2 の `initialize()` / `advance()`。
- Produces（builder 決定 1・6 の型どおり）:
  ```cpp
  struct StepFrame {
      double time = 0.0;
      State true_state = State::Zero();
      // 推定ブロック: 推定器有効時のみ値を持つ（無効時はBoth nullopt）。
      std::optional<State> estimate;
      std::optional<Eigen::Matrix3d> covariance;  // StateEstimator::covariance() の型
      // 該当 step で観測されたセンサー値のみ（無ければ nullopt）。
      std::optional<Observation> gps_observation;
      std::optional<Observation> encoder_ticks;   // EncoderSample.observation（ΔC_L, ΔC_R）
  };
  StepFrame reset(const ExperimentConfig& config);  // t=0 フレームを返す
  ExperimentResult result() const;
  ```

- [ ] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` に追加（config 値は既存テストの流儀に従う。以下は仕様レベルの記述）:
```cpp
// reset() は t=0 フレームを返す: 初期状態＋t=0 観測（due(0.0) は常に true）。
TEST(ExperimentRunnerTest, ResetReturnsInitialFrameAtT0) {
    rsse::ExperimentConfig config;  // encoders on（既定）
    config.estimator.enabled = true;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.sensors.gps.period = 0.1;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    config.initial_state = rsse::State{1.0, 2.0, 0.3};
    const rsse::StepFrame frame = rsse::ExperimentRunner(config).reset(config);

    EXPECT_DOUBLE_EQ(frame.time, 0.0);
    EXPECT_TRUE(frame.true_state.isApprox(config.initial_state));
    ASSERT_TRUE(frame.estimate.has_value());
    ASSERT_TRUE(frame.covariance.has_value());
    ASSERT_TRUE(frame.gps_observation.has_value());   // t=0 は常に due
    ASSERT_TRUE(frame.encoder_ticks.has_value());
}

// 無効なブロックは nullopt: 推定器 OFF なら estimate/covariance、GPS OFF なら gps_observation。
TEST(ExperimentRunnerTest, ResetFrameOmitsDisabledBlocks) {
    rsse::ExperimentConfig config;
    config.estimator.enabled = false;
    config.sensors.gps.enabled = false;
    config.sensors.encoders.enabled = false;
    const rsse::StepFrame frame = rsse::ExperimentRunner(config).reset(config);
    EXPECT_FALSE(frame.estimate.has_value());
    EXPECT_FALSE(frame.covariance.has_value());
    EXPECT_FALSE(frame.gps_observation.has_value());
    EXPECT_FALSE(frame.encoder_ticks.has_value());
}

// 別 config の reset() は新シナリオを立ち上げる（フレームが新初期状態を反映・RNG 再シード）。
TEST(ExperimentRunnerTest, ResetWithDifferentConfigStartsNewScenario) {
    rsse::ExperimentConfig a;
    rsse::ExperimentConfig b;
    b.initial_state = rsse::State{5.0, -1.0, 0.0};
    rsse::ExperimentRunner runner(a);
    runner.reset(a);
    const rsse::StepFrame frame = runner.reset(b);
    EXPECT_TRUE(frame.true_state.isApprox(b.initial_state));
}

// reset() は蓄積をクリアする: run() 後に reset() すると result() は t=0 のみ。
TEST(ExperimentRunnerTest, ResetClearsAccumulation) {
    rsse::ExperimentConfig config;  // estimator on（既定）
    rsse::ExperimentRunner runner(config);
    runner.run();
    runner.reset(config);
    const rsse::ExperimentResult r = runner.result();
    EXPECT_EQ(r.trajectory.size(), 1u);
    EXPECT_DOUBLE_EQ(r.trajectory[0].time, 0.0);
    EXPECT_EQ(r.estimates.size(), 1u);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: コンパイルエラー（`StepFrame` / `reset` / `result` 未定義）——valid な RED。

- [ ] **Step 3: 実装する**

1. `StepFrame` を上記どおり `ExperimentResult` の直後に定義（`#include <Eigen/Dense>` は既存 include 経由で可——`state_estimator.hpp` が `Eigen::Matrix3d` を使うため導入済み。未導入なら追加）。
2. `initialize()` を `StepFrame` 戻り化: t=0 で記録した GPS 観測と encoder ticks を捕捉する（`record_encoder_observation` を `Observation` 戻りへ変更——Task 2 の void 版から sig 変更。initialize 側の t=0 呼び出しは戻り値を使う）。記録完了後、t=0 フレーム `{0.0, simulator_->state(), estimator_ ? optional(estimator_->state()) : nullopt, estimator_ ? optional(estimator_->covariance()) : nullopt, gps_obs?, enc_ticks?}` を組み立てて返す。
3. 公開 `StepFrame reset(const ExperimentConfig& config)`: `return initialize(config);`（`initialize` 冒頭の `config_ = config` で新 config が反映される）。
4. 公開 `ExperimentResult result() const`: メンバ蓄積＋`warnings_` から組み立てて返す。未初期化（`run()`/`reset()` 前）でも空ベクタを返すだけで安全（builder 決定 8・ガード不要）。
5. `run()` は `initialize(config_)` の戻り値を無視する（挙動は Task 2 と不変）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS。

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp test/test_experiment_runner.cpp
git commit -m "[add] Add StepFrame, reset() and result() to ExperimentRunner."
```

### Task 4: `step(control)` ＋ 終端セマンティクス

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp` — `advance()` の `StepFrame` 戻り化、公開 `step()`、クラスコメント更新
- Test: `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: Task 3 の `StepFrame` / `reset()`。
- Produces: `std::optional<StepFrame> step(const Control&)`。bounded（duration 有）: 終端で `nullopt`（決定 7）。unbounded（`duration == nullopt`）: 無限にフレーム供給。`reset()` 前に呼ぶと `std::logic_error`（builder 決定 8）。

- [ ] **Step 1: 失敗するテストを書く**

```cpp
// reset() 前の step() は logic_error。
TEST(ExperimentRunnerTest, StepThrowsBeforeReset) {
    rsse::ExperimentConfig config;
    rsse::ExperimentRunner runner(config);
    EXPECT_THROW(runner.step(rsse::Control{1.0, 0.0}), std::logic_error);
}

// bounded: dt=0.01, duration=0.5 → n_steps=50。reset()＋50 歩は全て値（frame.time == k*dt）、51 歩目 nullopt。
TEST(ExperimentRunnerTest, BoundedStepReturnsNulloptAtEnd) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    for (long k = 1; k <= 50; ++k) {
        const std::optional<rsse::StepFrame> frame = runner.step(rsse::Control{1.0, 0.0});
        ASSERT_TRUE(frame.has_value());
        EXPECT_DOUBLE_EQ(frame->time, k * 0.01);
    }
    EXPECT_FALSE(runner.step(rsse::Control{1.0, 0.0}).has_value());
}

// unbounded: duration = nullopt → 1000 歩全て値。蓄積は t=0 ＋ 1000。
TEST(ExperimentRunnerTest, UnboundedStepNeverEnds) {
    rsse::ExperimentConfig config;
    config.simulation.duration = std::nullopt;
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    for (int i = 0; i < 1000; ++i) {
        ASSERT_TRUE(runner.step(rsse::Control{1.0, 0.0}).has_value());
    }
    EXPECT_EQ(runner.result().trajectory.size(), 1001u);
}

// 時変 control（決定 3）: v=1 を 10 歩、v=-1 を 10 歩 → x は上昇後下降（peak 超えで符号反転）。
TEST(ExperimentRunnerTest, TimeVaryingControlAffectsTrajectory) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};
    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    double peak_x = 0.0;
    for (int i = 0; i < 10; ++i) { peak_x = runner.step(rsse::Control{1.0, 0.0})->true_state[0]; }
    double end_x = 0.0;
    for (int i = 0; i < 10; ++i) { end_x = runner.step(rsse::Control{-1.0, 0.0})->true_state[0]; }
    EXPECT_GT(peak_x, 0.05);   // v=1 × 0.1s で +0.1 前後
    EXPECT_LT(end_x, peak_x);  // v=-1 が効いて下降
}

// 決定性（Review Focus「reset の決定性」）: 固定 control なら reset(config)＋n_steps 歩の
// result() が run() の result() と要素ごとに厳密一致。
TEST(ExperimentRunnerTest, StepSequenceMatchesRun) {
    rsse::ExperimentConfig config;  // GPS on・ノイズ OFF・推定器 OFF（決定性の純粋確認）
    config.sensors.gps.noise.enabled = false;
    config.process_noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    const rsse::ExperimentResult actual = runner.result();
    ASSERT_EQ(actual.trajectory.size(), expected.trajectory.size());
    for (std::size_t i = 0; i < expected.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(actual.trajectory[i].time, expected.trajectory[i].time);
        EXPECT_TRUE(actual.trajectory[i].state.isApprox(expected.trajectory[i].state));
    }
    ASSERT_EQ(actual.observations.size(), expected.observations.size());
    for (std::size_t i = 0; i < expected.observations.size(); ++i) {
        EXPECT_TRUE(actual.observations[i].observation.isApprox(expected.observations[i].observation));
    }
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: コンパイルエラー（`step` 未定義）——valid な RED。

- [ ] **Step 3: 実装する**

1. `advance()` を `StepFrame` 戻り化: 当該 step の GPS 観測と encoder ticks を捕捉し（`record_encoder_observation` の戻り値活用）、記録後にフレーム `{time, simulator_->state(), est?, cov?, gps_obs?, enc_ticks?}` を組み立てて返す（Task 3 の t=0 フレームと同構造。推定ブロックは `estimator_` 有効時のみ）。
2. 公開 `step()` を追加:
```cpp
std::optional<StepFrame> step(const Control& control) {
    if (!simulator_.has_value()) {
        throw std::logic_error("step() requires reset() first");
    }
    if (config_.simulation.duration.has_value()) {
        const long n_steps = static_cast<long>(
            std::lround(*config_.simulation.duration / config_.simulation.dt));
        if (static_cast<long>(step_count_) >= n_steps) {
            return std::nullopt;
        }
    }
    return advance(control);
}
```
3. クラスコメント更新: L61-63 の「step()/reset() は後で追加」記述を現行 API の説明に置換——`reset(config)` は t=0 フレームを返し、`step(control)` は 1 dt 進めてフレームを返す（bounded 終端で `nullopt`、unbounded は無限供給）。wall-clock との同期は呼び出し側（WebUI）の責務である注記を含める（決定 8: C++ 側は固定時間歩進のまま・決定性を壊さない）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS。

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp test/test_experiment_runner.cpp
git commit -m "[add] Add step() with bounded and unbounded termination to ExperimentRunner."
```

### Task 5: オドメトリ融合の等価性（step 経路の回帰ガード）

**Files:**
- Test: `test/test_experiment_runner.cpp`（テストのみ。等価性が崩れる場合のみ `include/robot_simulator_state_estimation/experiment_runner.hpp` の `advance()`/`reset()` を修正）

**Interfaces:**
- Consumes: Task 4 の `step()` / `result()`。
- Produces: なし（検証タスク）。Review Focus の「融合有効／無効での estimator 予測 control の分岐（指令 vs 実測）」を step() 文脈でカバーする。融合ロジック自体は Task 2 の回帰ネット（既存 run() テストの `PureOdometryDeadReckoningWhenGpsDisabled` / `WarnsWhenEstimatorEnabledWithoutEncoders` 等）が検証済みであり、本タスクは共有 `advance()` 経由の step() 経路が run() と同一であることを証明する。

- [ ] **Step 1: 失敗するテストを書く**

```cpp
// 融合有効（推定器＋encoders＋GPS、ノイズ OFF・固定 control）:
// step() 列の result() が run() の result() と要素ごとに一致。
// odometry_control_ の ZOH 経路が step() でも同一に働くことの証明。
TEST(ExperimentRunnerTest, FusionStepSequenceMatchesRun) {
    rsse::ExperimentConfig config;  // encoders on（既定）
    config.estimator.enabled = true;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    // trajectory / observations / encoder_observations / estimates の全要素を
    // 既存テストの流儀（time は EXPECT_DOUBLE_EQ、State/Observation は isApprox）で比較。
    const rsse::ExperimentResult actual = runner.result();
    ASSERT_EQ(actual.trajectory.size(), expected.trajectory.size());
    ASSERT_EQ(actual.observations.size(), expected.observations.size());
    ASSERT_EQ(actual.encoder_observations.size(), expected.encoder_observations.size());
    ASSERT_EQ(actual.estimates.size(), expected.estimates.size());
    for (std::size_t i = 0; i < expected.estimates.size(); ++i) {
        EXPECT_TRUE(actual.estimates[i].estimate.isApprox(expected.estimates[i].estimate));
    }
    // ... 残 3 ベクタも同様に要素比較（実装時に展開する）
}

// 融合無効（推定器 on・encoders OFF）: 指令 control 分岐の等価性。
// warnings（"encoders are disabled"）も一致すること。
TEST(ExperimentRunnerTest, NoFusionStepSequenceMatchesRun) {
    rsse::ExperimentConfig config;
    config.estimator.enabled = true;
    config.sensors.encoders.enabled = false;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    const rsse::ExperimentResult expected = rsse::ExperimentRunner(config).run();

    rsse::ExperimentRunner runner(config);
    runner.reset(config);
    const long n_steps = std::lround(*config.simulation.duration / config.simulation.dt);
    for (long k = 0; k < n_steps; ++k) {
        ASSERT_TRUE(runner.step(config.control).has_value());
    }
    const rsse::ExperimentResult actual = runner.result();
    EXPECT_EQ(actual.warnings, expected.warnings);
    // ... estimates / trajectory / observations を要素比較
}
```

- [ ] **Step 2: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: PASS（共有 `advance()` が正しければ最初から緑——characterization/regression ガードとして機能する）。FAIL の場合は `advance()` の融合分岐か `reset()` の再構築順序（builder 決定 3）に問題があるため、推測せず原因を特定して修正する。

- [ ] **Step 3: コミットする**

```bash
git add test/test_experiment_runner.cpp
git commit -m "[add] Add fusion-equivalence tests for the step() path."
```

---

## 完了後の確認（全タスク終了時）

- `ctest --preset debug` と `ctest --preset release` の両方が全 PASS（release は回帰ではないが preset 慣習上確認する）。
- CLI 手動確認: 既存の `--config` 付き実験が `run()` 経路で従来どおり動作すること（`./build/debug/source/robot_simulator_state_estimation --config <既存設定>`）。CLI は無変更のため予期した差分は出ないが、Task 1-2 のリファクタリング最終確認として一度実行する。
- レビュー委譲（AGENTS.md 慣行）: 各タスク完了後 = explorer（ブリーフと Global Constraints に対する diff の読み取り専用検証・指摘報告のみ）、全タスク完了後 = oracle（ブランチ全体レビュー）。
- コミットはタスクごと 5 件（Task 1〜5）。メッセージ形式 `[add]`/`[update]`・動詞原形・末尾ピリオド遵守。

---

### Task 6: `dt > 0` precondition ガード（フォローアップ追記 2026-12-24）

**背景:** 最終レビュー（oracle・2026-12-24）が、`reset()`/`step()` 内の `std::lround(*duration / dt)` は `dt <= 0` で未定義動作であり、プログラマチック経路に `dt` の検証がないことを指摘した（CLI 経路は `validate_experiment_config` で保護）。当初は計画スコープ外として見送っていた（SDD ledger Ruling 7）が、ユーザー指示により task として追加する。

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Test: `test/test_experiment_runner.cpp`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` に追加（既存テストのスタイルに従う）:

```cpp
TEST(ExperimentRunnerTest, ResetThrowsWhenDtNonPositive) {
    ExperimentConfig config;  // 既定は有効
    config.simulation.dt = 0.0;
    ExperimentRunner runner(config);
    EXPECT_THROW(runner.reset(config), std::invalid_argument);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: FAIL（現状 `reset()` は `dt = 0` でも `std::invalid_argument` を投げない——`lround(duration/dt)` の未定義動作や部品構築の例外など、別経路で失敗する）。

- [ ] **Step 3: 実装する**

`initialize()` 冒頭（最初の文として、`config_ = config` の前）にガードを追加する — 投げられたとき runner が直前の整合状態を保つ（例外アトミシティ）:

```cpp
if (!(config.simulation.dt > 0.0)) {
    throw std::invalid_argument("simulator.dt must be positive");
}
```

エラーメッセージは `library/config.cpp` の `validate_experiment_config` の既存文言（L582: `"simulator.dt must be positive"`）と一致させる。

あわせて `reset()` の doc コメントの precondition 行（「otherwise behavior is undefined」）を、「`dt <= 0` のとき `std::invalid_argument` を投げる」旨に更新する。

注意: `run()` の `dt <= 0` 挙動は未定義動作から `std::invalid_argument` に変化（意図的）。有効な config の出力は不変。既存テスト・呼び出しは `dt = 0` を渡さない（CLI は事前検証済み）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全 PASS（18/18 バイナリ・ExperimentRunner テストが +1）。

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp test/test_experiment_runner.cpp
git commit -m "[fix] Guard against non-positive dt in ExperimentRunner::initialize()."
```
