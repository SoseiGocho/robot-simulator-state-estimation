# AGENTS.md

## プロジェクト
2D移動ロボットのシミュレーターと、その中で動作するデータ同化状態推定器を比較・評価するソフトウェア。
現在はC++コア（シミュレーター・CLI・状態推定器・プロセスノイズ・推定誤差指標・ホイールエンコーダセンサ・オドメトリ融合）と、軌跡の可視化用Pythonツールが実装済み。GPS位置センサは観測間隔・ノイズ（ガウス／一様、組み合わせ可）・出力有無を設定可能で、観測値は専用CSVに記録される。ホイールエンコーダセンサは観測間隔・出力有無を設定可能で、観測値（量子化されたホイールティック増分）は専用CSVに記録される。状態推定器とエンコーダの両方が有効なとき、ホイールオドメトリが推定器の予測に融合される。以降の目標（未実装）：状態推定器のPythonインターフェース、リアルタイム描画WebUI、DNNによる非線形モデル近似、SQLiteによる実験データの蓄積・統計分析。

## ビルド & テスト
CMake 3.21 必須。必ずPresetを使う（`CMAKE_BUILD_TYPE` を手動で指定しない）。

```bash
cmake --preset debug
cmake --build --preset debug --parallel
ctest --preset debug
```

Release は `debug` を `release` に読み替える。
- ビルド出力先は preset ごとに固定：`build/debug`、`build/release`（ルート直下の `build/` ではない）。
- テストは `BUILD_TESTING=ON` でのみ構成される（preset が自動で有効化）。
- CI（`.github/workflows/ci.yml`）は ubuntu/windows/macos × debug/release のマトリクスで上記3コマンドをそのまま実行する。「必ずPresetを使う」は CI との互換性維持のため。

## コミットメッセージ
形式は `[接頭辞] 英文の説明`。Conventional Commits（`feat:` 等）は使わない。
- 接頭辞: `[add]`（新機能・新規ファイル）/ `[fix]`（不具合修正）/ `[update]`（既存の改修・整理）/ `[remove]`（削除）。
- 説明は英語、動詞の原形（`Add` / `Fix` / `Rename` 等）で始める。末尾にピリオドを付ける。
- 例: `[add] Add GPS sensor and injectable noise model.`、`[update] Integrate Google Test.`。

## 重要な制約・ハマりどころ
- **`third_party/eigen`、`third_party/nlohmann_json`、`third_party/googletest` は git submodule**。チェックアウト済みの場合でも新規クローン時は `git submodule update --init` が必要。未初期化ままだと構成が失敗する。CI の checkout にも `submodules: recursive` が必要（既に対応済み）。
- 実験設定は JSON ファイル（CLI の `--config`）で与えられる。スキーマと既定値は `include/robot_simulator_state_estimation/config.hpp` のコメントが正。CLI フラグは設定ファイルの値を上書きする。未知のキーはエラーで拒否する。`sensors.gps` セクションで GPS センサ（ON/OFF、観測間隔、ノイズの種類・パラメータ、出力）を設定する。`sensors.encoders` セクションでホイールエンコーダセンサ（ON/OFF、観測間隔、出力）、`robot` セクションでロボット物理パラメータ（車輪半径・トレッド幅・エンコーダ分解能）を設定する。
- テストは Google Test（`third_party/googletest` submodule、v1.18.0）を使う。各テスト実行ファイルは `GTest::gtest_main` をリンクし、`TEST()` マクロで書く。`add_test` は実行ファイル1つにつき1件登録する既存形式を維持する。
- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）。
- パブリックヘッダは `include/robot_simulator_state_estimation/` 配下。`library/` はこの include を PUBLIC で取り込む。
- **各ディレクトリはホワイトリスト方式の `.gitignore`**（`*` + `!/ファイル名`）を使う。`include/`、`library/`、`source/`、`test/`、`script/` 等に新規ファイルを追加した際は、そのディレクトリの `.gitignore` に `!/ファイル名` を追記しないと git に黙って無視される。ファイル削除時は対応するホワイトリスト記述も削除する。

## 構造（所有権・エントリポイント）
- `include/` — パブリックヘッダ（ライブラリ・実行ファイル双方が依存）。
- `library/` — `robot_simulator_state_estimation_lib`（静的/共有ライブラリ）。コア実装を置く。
- `source/` — CLI実行ファイル `robot_simulator_state_estimation`（`main.cpp`）。
- `test/` — テスト（Google Test）。
- `script/` — 補助スクリプト（matplotlib。環境管理は`uv`）。`plot_trajectory.py`（軌跡プロット）、`run_experiment.py`（実験タスクランナー）。
- `third_party/` — Eigen3、nlohmann/json、GoogleTest（いずれも submodule）。コア以外の実装は置かない。
- `wasm/` — WASM バインディング（Emscripten/embind。`binding.cpp`、Node テストハーネス `test/harness.test.js`）。
- `.github/` — CIワークフロー（`workflows/ci.yml`）。
- `document/` — 実装計画（`plan/`）とアーキテクチャ決定記録（`architecture_decision_record/`）。

実装計画の運用: 計画は `document/plan/YYYY-MM-DD-<feature>.md` に作成する。`writing-plans` / `executing-plans` スキルを使う場合も、配置はスキルの既定（`docs/superpowers/plans/`）ではなく本規約に従う。テンプレートは `document/plan/TEMPLATE.md`。各タスクは TDD・preset・ホワイトリスト `.gitignore` の既存規約に従い、恒久知識（ビルド・制約）は計画に写さない。

SDD 実行時のレビュー委譲: 実装計画を `subagent-driven-development` で実行するととき、各タスクの実装完了後は個別レビューを explorer agent へ委譲する（ブリーフと Global Constraints に対する diff の読み取り専用検証。指摘の報告のみで変更はしない）。全タスクの実装完了後は、ブランチ全体のレビューを oracle agent へ委譲する。全工程終了時の対応 SDD ワークスペース（`.superpowers/sdd/<計画名>/`）の削除は、レビューの Critical / Important / Minor の全ておよびフォローアップ項目がない場合に限り許可する。

ADR の運用: 機能横断・既存の決定を覆すアーキテクチャ上の決定は、アーキテクチャ決定記録（ADR）として `document/architecture_decision_record/YYYY-MM-DD-<topic>.md` に作成する。テンプレートは `document/architecture_decision_record/TEMPLATE.md`。各 ADR はタイトルに決定日を含め、Status（Proposed / Accepted / Deprecated / Superseded）・Context・Decision・Consequences の節を持つ。既存の決定・ADR を置き換える場合は Status 欄に置き換え元を記す。ADR を実装する計画は、その `Spec:` 欄から ADR を参照する。ADR は「なぜ」（決定と根拠）を、実装計画は「どう」（TDD タスク分割）を記録する。

## 追加が期待される今後の方針（未実装・未検証）
WebUI・DNN・SQLite は計画段階。実装が始まるまで本ファイルには書かない。
Pythonツール（軌跡可視化・実験タスクランナー）は実装済み（`script/README.md`参照）。他言語の実装開始時に、各言語のビルド/テストコマンドと配置場所をここに追記する。
