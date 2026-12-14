# KalmanFilter 統合 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** `ExtendedKalmanFilter` と `LinearKalmanFilter` を単一のモデル非依存 `KalmanFilter` クラスに統合し、ファクトリが推定器の型ごとに Integrator を選択するようにする。

**Architecture:** EKF 本体を新ヘッダ `kalman_filter.hpp` へそのまま移設する（クラス名 `KalmanFilter`、既定 Integrator は `Euler+Unicycle`）。ファクトリは両型とも Integrator を明示注入し（"ekf" → Euler+Unicycle、"kf" → Euler+Linearized）、EKF/KF の区別をモデル構成に帰する。設定文字列・CLI・JSON スキーマは不変で、実験挙動は要素単位で保存する。

**Tech Stack:** C++20, CMake（preset）, Eigen3, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-14-kalman-filter-unification.md`

## Global Constraints

- 実験挙動は要素単位で保存すること。KF の θ=0 固定線形化による発散（比較実験の要点）を含む。線形化は推定とともに動かさない。
- 設定文字列 "ekf" / "kf"・CLI フラグ・JSON スキーマは不変。
- `KalmanFilter` の既定 Integrator は `EulerIntegrator(UnicycleKinematics)`（4引数構築を維持）。ファクトリは両型とも明示注入する。
- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`。CMake 3.21 以上。必ず preset を使う（`cmake --preset debug` / `ctest --preset debug`）。
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。ファイルの追加・削除は対応するエントリの追加・削除と同期すること。
- テスト実行ファイルの増減は `test/CMakeLists.txt`（add_executable / target_link_libraries / add_test）、`AGENTS.md` のテスト一覧、`README.md` のテスト一覧と同期すること。
- コミットメッセージは `[接頭辞] 英文の説明.`（接頭辞: [add] / [fix] / [update] / [remove]、動詞原形、末尾ピリオド）。

## Review Focus

- ファクトリ "kf" 分岐が線形化 Integrator の注入を忘れると静かに EKF 化し、比較実験の要点である発散挙動が失われる → Task 2 の挙動ベース・ファクトリテスト（type "kf" → `EulerIntegrator(LinearizedUnicycleKinematics)` のステップ一致）で固定する。
- 削除クラスの残参照（include・dynamic_cast・`.gitignore`・CMake）→ Task 1・Task 3 で grep ゼロ確認＋全件 ctest で検証する。
- テスト移行漏れ → Task 2 で `test_kf.cpp` を削除する前に、KF 固有テスト（直線予測・F_lin 共分散伝播・発散・θ wrap）が `test_kalman_filter.cpp` に存在することを確認する。

---

### Task 1: ExtendedKalmanFilter → KalmanFilter リネーム

**Files:**
- Create: `include/robot_simulator_state_estimation/kalman_filter.hpp`
- Create: `test/test_kalman_filter.cpp`
- Modify: `include/robot_simulator_state_estimation/state_estimator_factory.hpp`（"ekf" 分岐）
- Modify: `test/test_kf.cpp`（`ExtendedKalmanFilter` 参照の差し替え）
- Modify: `include/robot_simulator_state_estimation/.gitignore`、`test/.gitignore`、`test/CMakeLists.txt`、`AGENTS.md`、`README.md`
- Delete: `include/robot_simulator_state_estimation/extended_kalman_filter.hpp`、`test/test_ekf.cpp`

**Interfaces:**
- Consumes: `Integrator` / `EulerIntegrator`（`integrator.hpp`）、`UnicycleKinematics`（`kinematics.hpp`）、`StateEstimator`（`state_estimator.hpp`）、`detail::normalize_angle`（`angle.hpp`）、`State` / `Control` / `Observation`（`type.hpp`）
- Produces: `class KalmanFilter final : public StateEstimator` — コンストラクタ `KalmanFilter(const State& initial_state, const Eigen::Matrix3d& initial_covariance, const Eigen::Matrix3d& process_noise_density, const Eigen::Matrix2d& observation_covariance, std::unique_ptr<Integrator> integrator = std::make_unique<EulerIntegrator>(std::make_unique<UnicycleKinematics>()))`。本体は現行 `ExtendedKalmanFilter` と同一。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_ekf.cpp` の9テストを `test/test_kalman_filter.cpp` へそのまま移行する:
- スイート名 `ExtendedKalmanFilterTest` → `KalmanFilterTest`、クラス名 `ExtendedKalmanFilter` → `KalmanFilter`、include → `robot_simulator_state_estimation/kalman_filter.hpp`
- テスト名・アサーションは変更しない: `PredictMatchesEulerIntegrator`、`PredictMatchesInjectedExactIntegrator`、`CovariancePropagation`、`CovarianceUsesPrePredictionJacobian`、`ExactObservationZeroNoise`、`SingularInnovationCovarianceStaysFinite`、`UpdateCorrectsTowardObservation`、`ThetaWrappedAfterUpdate`、`TracksConsistentTruth`

あわせて:
- `test/CMakeLists.txt`: `test_ekf` のブロックを `test_kalman_filter` のブロックへ差し替え（`add_executable` / `target_link_libraries` / `add_test`、ライブラリは `robot_simulator_state_estimation_lib` + `GTest::gtest_main`）
- `test/.gitignore`: `!/test_kalman_filter.cpp` を追加、`!/test_ekf.cpp` を削除
- `include/robot_simulator_state_estimation/.gitignore`: `!/kalman_filter.hpp` を追加、`!/extended_kalman_filter.hpp` を削除

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_kalman_filter`
Expected: コンパイルエラー（`KalmanFilter` / `kalman_filter.hpp` 未定義）— valid な RED

- [ ] **Step 3: リネームを実装する**

1. `include/robot_simulator_state_estimation/kalman_filter.hpp` を作成: `ExtendedKalmanFilter` の本体をそのまま移設（インガード `ROBOT_SIMULATOR_STATE_ESTIMATION_KALMAN_FILTER_HPP`、クラス名 `KalmanFilter`、コメントはモデル非依存に書き直し — "EKF" と書かず「Integrator を注入可能なカルマンフィルタ（既定は Euler + ユニサイクル）」と表現する）。
2. `state_estimator_factory.hpp`: include を `kalman_filter.hpp` へ変更。"ekf" 分岐を `KalmanFilter` へ差し替え、`std::make_unique<EulerIntegrator>(std::make_unique<UnicycleKinematics>())` を明示注入。「kf" 分岐（`LinearKalmanFilter`）は本タスクでは変更しない。ファクトリのコメントもモデル非依存の表現に更新する。
3. `test/test_kf.cpp`: `MatchesEKFWithSameIntegrator` 内の `ExtendedKalmanFilter` 参照を `KalmanFilter` に差し替え（include も差し替え）。このテストは「同一注入下の KalmanFilter ≡ LinearKalmanFilter」の等価性証明として残し、Task 3 での削除の根拠とする。
4. `extended_kalman_filter.hpp` と `test/test_ekf.cpp` を削除。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全テスト PASS（`test_kf` の `MatchesEKFWithSameIntegrator` 含む）

- [ ] **Step 5: ドキュメントを同期してコミットする**

`AGENTS.md` の `test/` テスト一覧: `test_ekf` → `test_kalman_filter`（`test_kf` は残る）。`README.md` のテスト一覧も同様に差し替え。

```bash
git add include/robot_simulator_state_estimation/kalman_filter.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        include/robot_simulator_state_estimation/state_estimator_factory.hpp \
        test/test_kalman_filter.cpp test/test_kf.cpp test/.gitignore \
        test/CMakeLists.txt AGENTS.md README.md
git rm include/robot_simulator_state_estimation/extended_kalman_filter.hpp test/test_ekf.cpp
git commit -m "[update] Rename ExtendedKalmanFilter to KalmanFilter."
```

### Task 2: ファクトリ "kf" 切替＋KF テスト移行

**Files:**
- Create: `test/test_state_estimator_factory.cpp`
- Modify: `include/robot_simulator_state_estimation/state_estimator_factory.hpp`（"kf" 分岐）
- Modify: `test/test_kalman_filter.cpp`（線形化構成テストの追加）
- Modify: `test/.gitignore`、`test/CMakeLists.txt`、`AGENTS.md`、`README.md`
- Delete: `test/test_kf.cpp`

**Interfaces:**
- Consumes: `KalmanFilter`（Task 1）、`create_state_estimator` / `derive_observation_covariance`（`state_estimator_factory.hpp`）、`LinearizedUnicycleKinematics`（`kinematics.hpp`）
- Produces: ファクトリ "kf" 分岐 = `KalmanFilter` + 明示的 `EulerIntegrator(LinearizedUnicycleKinematics)`。挙動ベースのファクトリテスト。

**TDD 注記:** Task 2・3 は挙動保存リファクタリングであり、厳密な RED-GREEN は行わない。移行テストは切替前後とも GREEN（characterisation）であり、検証は全件回帰による。

- [ ] **Step 1: KF 挙動テストを test_kalman_filter.cpp へ移行する**

以下の4テストを「線形化構成」として追加する（`EulerIntegrator(LinearizedUnicycleKinematics)` を明示注入。EKF スイートの既定構成テストは変更しない）:
- `PredictStraightLineLinearized`（`LinearKalmanFilterTest.PredictStraightLine` から: 直線予測 x += v·dt）
- `CovariancePropagationLinearized`（`LinearKalmanFilterTest.CovariancePropagation` から: F_lin 手計算期待値 `P = F_lin·P·F_linᵀ + Q`、線形化は推定と無関係）
- `ThetaStaysWrappedLinearized`（`LinearKalmanFilterTest.ThetaStaysWrapped` から: 2000ステップの回転で +π を横断し wrap される）
- `DivergesFromNonlinearButStaysFinite`（同名テストから: `ExactIntegrator` の真値との乖離が拡大し続けるが共分散は有限）

重複排除（移行しない — EKF スイートの同一テストでカバー済み）:
- `ExactObservationZeroNoise`、`SingularInnovationCovarianceStaysFinite`、`UpdateCorrectsTowardObservation`（EKF スイートと同一内容）
- `PredictMatchesInjectedUnicycleEuler`（注入 Integrator が新既定と同一。`PredictMatchesEulerIntegrator` でカバー）

- [ ] **Step 2: test_state_estimator_factory.cpp を作成する**

`test_kf.cpp` からの移行・書き直し:
- `BuildsFilterByType` → 挙動ベースに書き直し（dynamic_cast は使わない）:
  - type "ekf": `create_state_estimator` の結果が `EulerIntegrator(UnicycleKinematics)` のステップと一致（ω ≠ 0 の制御で非線形ステップを確認）
  - type "kf": 同一検査を `EulerIntegrator(LinearizedUnicycleKinematics)` とのステップ一致に対して行う（Review Focus ① の固定。`DefaultIntegratorIsEulerOnLinearizedModel` の手計算値 `{0.01, 0.005, 0.505}`（x0=(0,0,0.5), u=(1.0,0.5), dt=0.01）を期待値に使う）
- `SetsInitialCovariance`、`UnknownTypeThrows` → そのまま移設
- `DeriveObservationCovarianceTest` × 4（`ExplicitBothComponents`、`FallbackToGpsNoise`、`FallbackToZero`、`PartialRSetsWarning`）→ そのまま移設
- `test/CMakeLists.txt` にブロック追加、`test/.gitignore` に `!/test_state_estimator_factory.cpp` 追加

- [ ] **Step 3: 切替前の GREEN を確認する（characterisation）**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全 PASS（ファクトリは旧クラスを返すが、挙動テストは明示注入・ステップ一致で新旧両方で成立する）

- [ ] **Step 4: ファクトリ "kf" 分岐を切り替える**

`state_estimator_factory.hpp`: "kf" 分岐を `KalmanFilter` + 明示的 `std::make_unique<EulerIntegrator>(std::make_unique<LinearizedUnicycleKinematics>())` へ変更。`linear_kalman_filter.hpp` の include を削除。コメントの型ごとの Integrator 説明を確認・更新する。

- [ ] **Step 5: test_kf.cpp を削除し、全件回帰を確認する**

`test/test_kf.cpp` を削除する（`MatchesEKFWithSameIntegrator` は同クラス比較となり無意味化。Task 1 までの等価性証明は記録済み）。`test/CMakeLists.txt` のブロック・`test/.gitignore` のエントリを削除し、`AGENTS.md` / `README.md` の一覧で `test_kf` → `test_state_estimator_factory` に差し替え。

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全 PASS。`grep -rn "LinearKalmanFilter\|linear_kalman_filter" include/ library/ source/ test/` はヘッダ自身と `.gitignore` のみ（参照ゼロのデッドコード状態 — Task 3 で削除。タスク間の中間状態として意図的）。

- [ ] **Step 6: コミットする**

```bash
git add include/robot_simulator_state_estimation/state_estimator_factory.hpp \
        test/test_kalman_filter.cpp test/test_state_estimator_factory.cpp \
        test/.gitignore test/CMakeLists.txt AGENTS.md README.md
git rm test/test_kf.cpp
git commit -m "[update] Select KalmanFilter with explicit integrator per estimator type."
```

### Task 3: LinearKalmanFilter の削除

**Files:**
- Delete: `include/robot_simulator_state_estimation/linear_kalman_filter.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/linear_kalman_filter.hpp` エントリ削除）

Task 2 後、このクラスへの参照はゼロ（デッドコード）。

- [ ] **Step 1: 残参照ゼロを確認する**

Run: `grep -rn "LinearKalmanFilter\|linear_kalman_filter" --include="*.hpp" --include="*.cpp" --include="*.txt" include/ library/ source/ test/`
Expected: 出力なし（`.gitignore` は対象外）

- [ ] **Step 2: 削除して全件回帰する**

`linear_kalman_filter.hpp` を削除し、`include/robot_simulator_state_estimation/.gitignore` からエントリを削除。

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全 PASS

- [ ] **Step 3: コミットする**

```bash
git add include/robot_simulator_state_estimation/.gitignore
git rm include/robot_simulator_state_estimation/linear_kalman_filter.hpp
git commit -m "[remove] Delete LinearKalmanFilter after KalmanFilter unification."
```