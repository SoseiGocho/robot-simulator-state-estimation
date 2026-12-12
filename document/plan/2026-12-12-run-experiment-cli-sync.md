# run_experiment.py / ドキュメント同期 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** `script/run_experiment.py` を C++ CLI の全フラグ（意図的に非公開の出力パス上書きを除く）に対応させ、保存される `config.json` を再実行可能にする。あわせて `README.md` / `script/README.md` をプログラム現状と同期する。

**Architecture:** 3 層構成——(1) ランナーの保存ロジック修正（`DEFAULT_CONFIG` を C++ 既定値まで完成させ、保存時に `types` へ非活性なノイズパラメータを除去）、(2) 欠落フラグの argparse・有効設定マージ・コマンド組み立てへの追加、(3) ドキュメント同期。C++ 側は変更しない（「JSON キーの存在＝明示指定」という整合性チェック設計は意図的）。

**Tech Stack:** Python 3.10+（uv スクリプトプロジェクト）、pytest（新規 dev 依存）、Markdown。

**Spec:** なし。`source/main.cpp`（`print_usage`）、`library/config.cpp`（`parse_noise` / `check_noise_param_consistency`）、`include/robot_simulator_state_estimation/config.hpp`（スキーマ注释）の調査知見に基づく。その旨を実行時の ledger に残す。

## Global Constraints

- Python ≥ 3.10。`script/` は uv スクリプトプロジェクト。スクリプト実行は `cd script && uv run ...`
- C++ 側の挙動・インターフェースは変更しない（JSON キー存在＝明示指定の設計は意図的）
- コミットメッセージは `[add] / [fix] / [update] / [remove] 英文説明.` 形式（Conventional Commits 接頭辞は使わない）
- `script/` はホワイトリスト方式 `.gitignore`。新規ファイルは `!/ファイル名` の追記が必須
- エンドツーエンド検証には `build/debug/source/robot_simulator_state_estimation` を使う（未ビルドなら `cmake --preset debug && cmake --build --preset debug --parallel`）

## Review Focus

- 全ノイズ型の組み合わせ（gaussian / uniform / spike / 複数併用）で保存済み `config.json` を再実行できること → Task 1 の Step 6 で検証
- estimator の `r_x` / `r_y` 片方のみ指定時、C++ は警告上 GPS ノイズ共分散へフォールバックする。ランナーは素通しし、保存設定に欠測側を捏造しないこと → Task 2 のテスト
- `--gps off --estimator on` の組み合わせ（R がゼロ行列）で実行が成立すること → Task 2 の Step 5 で検証
- `--out none` / `--gps-out none` / `--estimator-out none` のとき CSV が書かれず、強制パス指定が無害であること → Task 2 のテスト

---

### Task 1: config.json の再実行可能性（バグ修正）

**背景（実証済みバグ）:** `DEFAULT_CONFIG` は常に `noise.sigma` / `noise.range` を含むため、保存される `config.json` には両方が常に明示キーとして入る。C++ パーサはキー存在を明示指定とみなしパラメータと `types` の整合を強制する（`library/config.cpp:263-278`）。その結果、既定 `types: ["gaussian"]` の保存設定を再実行すると `Error: field 'range' requires 'uniform' in 'types'`（exit=1）で失敗する。ノイズモデルは `types` に載った型の成分のみ構築するため（`noise_model.hpp:182-193`）、非活性パラメータの除去は挙動を変えない。除去されるのは無効な既定値のみ（成功した実行では明示指定パラメータは常に整合チェックを通過している）。

**Files:**
- Modify: `script/run_experiment.py`
- Create: `script/test_run_experiment.py`
- Modify: `script/pyproject.toml`、`script/uv.lock`、`script/.gitignore`

**Interfaces:**
- Consumes: —
- Produces:
  - `prune_inactive_noise_params(config: dict) -> dict` — 純粋関数。`sensors.gps.noise.sigma` を `types` に `"gaussian"` がない限り、`range` を `"uniform"` がない限り、`spike_probability` / `spike_sigma` を `"spike"` がない限り除去。`build_effective_config` の末尾（return 直前）で呼ぶ。
  - `DEFAULT_CONFIG` — `process_noise` / `estimator` セクションと spike 既定値を追加（`estimator` は `r_x` / `r_y` を**含めない**）
  - `make_args(**overrides)` テストヘルパ（Task 2 で拡張される）

- [x] **Step 1: pytest 環境を整える**

`script/pyproject.toml` に追加:

```toml
[dependency-groups]
dev = ["pytest>=8"]
```

Run: `cd script && uv lock && uv sync`
`script/.gitignore` の `!/uv.lock` の後に `!/test_run_experiment.py` を追記する。

- [x] **Step 2: 失敗するテストを書く**

`script/test_run_experiment.py` を作成する。以降のタスクで使うため、全属性を既定 None で持つ `argparse.Namespace` を返すヘルパを必ず置く:

```python
import argparse
import run_experiment

def make_args(**overrides):
    base = dict(config=None, v=None, w=None, dt=None, duration=None, seed=None,
                initial_x=None, initial_y=None, initial_theta=None,
                gps=None, gps_period=None, gps_noise=None, gps_noise_type=None,
                gps_noise_sigma=None, gps_noise_range=None)
    base.update(overrides)
    return argparse.Namespace(**base)
```

テストは次の 3 つ:

- `test_default_config_matches_cpp_defaults` — `DEFAULT_CONFIG` に `process_noise`（`enabled: False`, `sigma_x/y/theta: 0.1`）、`estimator`（`enabled: False`, `type: "ekf"`, `q_*: 0.1`, `p0_x/y: 1.0`, `p0_theta: 0.5`, `output`）、gps noise の `spike_probability: 0.05` / `spike_sigma: 1.0` が存在する。`estimator` に `r_x` / `r_y` が**存在しない**こともアサートする（未設定は意味を持つため）。
- `test_prune_removes_inactive_noise_params` — `types=["gaussian"]` → `range` 除去、`types=["uniform"]` → `sigma` 除去、`types=["spike"]` → `sigma` + `range` 除去で `spike_probability` / `spike_sigma` は残る、`types=["gaussian","uniform"]` → 両方残る。
- `test_effective_config_is_reproducible` — 既定 `make_args()` で `build_effective_config(make_args())` を呼び、結果に存在する各ノイズパラメータ（`sigma` / `range` / `spike_probability` / `spike_sigma`）について、対応する型が `types` に含まれることをアサートする。

- [x] **Step 3: テストを実行して RED を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: FAIL（`DEFAULT_CONFIG` のセクション欠落、`prune_inactive_noise_params` 未定義）

- [x] **Step 4: 実装する**

1. `DEFAULT_CONFIG` に追加:
   - `sensors.gps.noise`: `"spike_probability": 0.05`、`"spike_sigma": 1.0`
   - `process_noise`: `{"enabled": False, "sigma_x": 0.1, "sigma_y": 0.1, "sigma_theta": 0.1}`
   - `estimator`: `{"enabled": False, "type": "ekf", "q_x": 0.1, "q_y": 0.1, "q_theta": 0.1, "p0_x": 1.0, "p0_y": 1.0, "p0_theta": 0.5, "output": {"format": "csv", "path": "estimate.csv"}}`（`r_x` / `r_y` は含めない）
2. `prune_inactive_noise_params(config)` を Interfaces のルールで追加し、`build_effective_config` の末尾で適用して返す。

- [x] **Step 5: テストを実行して GREEN を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: PASS

- [x] **Step 6: エンドツーエンド検証（保存設定の再実行）**

```bash
cd script
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify --duration 1
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify --duration 1 --gps-noise-type uniform
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify --duration 1 --gps-noise-type spike
```

各実行ディレクトリの `config.json` をバイナリへ直接渡して再実行する（出力先は /tmp へ）:

```bash
./build/debug/source/robot_simulator_state_estimation \
    --config <保存された config.json> \
    --output /tmp/opencode/rse-verify/replay.csv \
    --gps-output /tmp/opencode/rse-verify/replay_gps.csv
```

Expected: 3 件とも exit 0（修正前は gaussian のケースが `field 'range' requires 'uniform' in 'types'` で失敗）

- [x] **Step 7: コミットする**

```bash
git add script/run_experiment.py script/test_run_experiment.py \
    script/pyproject.toml script/uv.lock script/.gitignore
git commit -m "[fix] Make saved experiment configs re-runnable by pruning inactive noise parameters."
```

### Task 2: 欠落フラグの対応

**Files:**
- Modify: `script/run_experiment.py`
- Test: `script/test_run_experiment.py`

**Interfaces:**
- Consumes: Task 1 の `make_args` ヘルパ（新属性で拡張する）と `prune_inactive_noise_params`
- Produces: 新規 argparse 引数とマッピング（下表）。Task 4 のドキュメント作業が本一覧を参照する。

**フラグ一覧（公開 19 + 強制 1）:**

| 分類 | フラグ | argparse |
| --- | --- | --- |
| 軌跡出力 | `--out` | `choices=["csv", "none"]` |
| プロセスノイズ | `--process-noise` | `choices=["on", "off"]` |
| 〃 | `--process-noise-sigma-x` / `-y` / `-theta` | `type=float` |
| GPS スパイクノイズ | `--gps-noise-spike-probability` / `--gps-noise-spike-sigma` | `type=float` |
| GPS 出力 | `--gps-out` | `choices=["csv", "none"]` |
| 推定器 | `--estimator` | `choices=["on", "off"]` |
| 〃 | `--estimator-type` | `choices=["ekf", "kf"]`（早期失敗。C++ 側 `validate_experiment_config` でも検証済み） |
| 〃 | `--estimator-q-x` / `-y` / `-theta`、`--estimator-r-x` / `-y`、`--estimator-p0-x` / `-y` / `-theta` | `type=float` |
| 〃 | `--estimator-out` | `choices=["csv", "none"]` |
| 推定器出力パス | `--estimator-output` | **公開しない** — `build_command` が常に `--estimator-output <run_dir>/estimate.csv` を付加（`--output` / `--gps-output` と同じ扱い。estimator off 時は無害） |

あわせて:
- `--gps-noise-type` のヘルプを「(gaussian, uniform)」→「(gaussian, uniform, spike)」に修正
- モジュール docstring の成果物記述に `estimate.csv`（推定器有効時）を追記

**build_effective_config のマッピング:**
- `output.format` ← `args.out`
- `process_noise.enabled` / `.sigma_x` / `.sigma_y` / `.sigma_theta` ← 対応引数
- `sensors.gps.noise.spike_probability` / `.spike_sigma` ← 対応引数
- `sensors.gps.output.format` ← `args.gps_out`
- `estimator.enabled` / `.type` / `.q_x` / `.q_y` / `.q_theta` / `.p0_x` / `.p0_y` / `.p0_theta` ← 対応引数
- `estimator.r_x` / `.r_y` ← **指定されたときのみ**（未指定のとき dict にキーを存在させない。未設定は「R を GPS ノイズ共分散から導く」という意味を持つため）
- `estimator.output.format` ← `args.estimator_out`

**build_command:** 新フラグは指定時のみ素通し（既存と同じパターン）。常に `--estimator-output <run_dir>/estimate.csv` を付加する。

- [x] **Step 1: 失敗するテストを書く**

`make_args` の base に新属性（既定 None）を追加し、次のテストを追加する:

- `test_build_command_passes_new_flags_only_when_given` — 全引数を指定した Namespace でコマンドに各フラグと値が含まれること。未指定のとき含まれないこと。
- `test_build_command_forces_estimator_output_into_run_dir` — `--estimator-output` が常に `<run_dir>/estimate.csv` 付きで含まれること（estimator 引数なしでも）。
- `test_build_effective_config_maps_new_overrides` — 各マッピング先パスに値が入ること（`--out none` → `output.format == "none"` 等）。
- `test_r_stays_absent_when_not_given` — `--estimator-r-x` 未指定のとき、`estimator` セクションに `r_x` / `r_y` キーが存在しないこと。

- [x] **Step 2: テストを実行して RED を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: FAIL（unrecognized arguments エラー、マッピング欠落）

- [x] **Step 3: 実装する**

argparse 追加・`build_effective_config` マッピング・`build_command` 素通しと強制付加・ヘルプ文言・docstring を上表どおり実装する。

- [x] **Step 4: テストを実行して GREEN を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: PASS（既存テストも green のまま）

- [x] **Step 5: エンドツーエンド検証**

```bash
cd script
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify2 --duration 2 \
    --estimator on --process-noise on --gps-noise-type gaussian+uniform
# 期待: run_dir に estimate.csv がある。config.json に estimator / process_noise セクションがある

./build/debug/source/robot_simulator_state_estimation \
    --config <保存された config.json> \
    --output /tmp/opencode/rse-verify2/replay.csv \
    --gps-output /tmp/opencode/rse-verify2/replay_gps.csv \
    --estimator-output /tmp/opencode/rse-verify2/replay_est.csv
# 期待: exit 0

uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify2 --duration 1 \
    --out none --gps-out none --estimator-out none
# 期待: 成功するが run_dir に CSV が書かれない

uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify2 --duration 1 \
    --gps off --estimator on
# 期待: 成功する（R ゼロ行列の組み合わせ。estimate.csv は書かれる）
```

- [x] **Step 6: コミットする**

```bash
git add script/run_experiment.py script/test_run_experiment.py
git commit -m "[add] Support the remaining simulator CLI flags in run_experiment.py."
```

### Task 3: README.md 同期

Task 1・2 とは独立して実施できる（記述対象は C++ CLI の現状）。

**Files:**
- Modify: `README.md`

- [x] **Step 1: CLI オプション表に 16 行を追加する**

既定値は `source/main.cpp` の `print_usage` と突き合わせて記載する:
- `--process-noise`（on/off、既定 off）、`--process-noise-sigma-x` / `-y` / `-theta`（既定 0.1）
- `--estimator`（on/off、既定 off）、`--estimator-type`（ekf/kf、既定 ekf）、`--estimator-q-x` / `-y` / `-theta`（既定 0.1）、`--estimator-r-x` / `-y`（既定: GPS ノイズ共分散から導出）、`--estimator-p0-x` / `-y`（既定 1.0）、`--estimator-p0-theta`（既定 0.5）、`--estimator-out`（csv/none、既定 csv）、`--estimator-output`（既定 estimate.csv）

- [x] **Step 2: 設定ファイルのスキーマ例に `process_noise` と `estimator` セクションを追加する**

`include/robot_simulator_state_estimation/config.hpp:83-88, 107-128` の注释と突き合わせる。`estimator.r_x` / `r_y` は省略可（未設定時 GPS ノイズ共分散）である旨も注記する。

- [x] **Step 3: 概要と構造表を修正する**

- 概要: 状態推定器（EKF / KF）とプロセスノイズが実装済みである旨を述べる（現状は「シミュレーター、CLI」と可視化ツールのみの記述）。
- 構造表のテスト一覧に `test_process_noise`、`test_noisy_simulator`、`test_ekf`、`test_kf` を追加（計 11 個。AGENTS.md の一覧と一致させる）。
- 「プロットの利用」付近に実験タスクランナー（`script/README.md`）へのポインタを 1 行追加する。

- [x] **Step 4: 検証する**

表の全行を `./build/debug/source/robot_simulator_state_estimation --help` の出力と突き合わせ、欠落・誤った既定値がないことを確認する。

- [x] **Step 5: コミットする**

```bash
git add README.md
git commit -m "[update] Sync README with the current CLI flags and config schema."
```

### Task 4: script/README.md 同期

Task 2 の完了を前提とする（記載するフラグ一覧が Task 2 の成果物と一致する必要がある）。

**Files:**
- Modify: `script/README.md`

- [x] **Step 1: オプション表を補完する**

Task 2 で公開したフラグを全て追加する: `--out`、`--gps`、`--gps-noise`、`--gps-noise-spike-probability` / `--gps-noise-spike-sigma`、`--gps-out`、`--process-noise` ×4、`--estimator` ×11（`--estimator-type` を含む）。加えて「出力パス（`--output` / `--gps-output` / `--estimator-output`）はランナーが実行ディレクトリへ強制する」旨を 1 行注記する。

- [x] **Step 2: 成果物表に `estimate.csv` を追加する**

内容列は `time,est_x,est_y,est_theta`（推定器有効時に書き込まれる）と記載する。

- [x] **Step 3: 再現性の注記を追加する**

`config.json` は `--config` でそのまま再実行できる設定である旨（Task 1 以降の挙動）を「実験タスクランナー」節に追記する。

- [x] **Step 4: 検証する**

オプション表を `cd script && uv run run_experiment.py --help` の出力と 1 行ずつ突き合わせる。

- [x] **Step 5: コミットする**

```bash
git add script/README.md
git commit -m "[update] Document the full flag set and estimate.csv in script README."
```

---

## 完了条件

- `cd script && uv run pytest test_run_experiment.py -v` が全パス
- 全ノイズ型の組み合わせで保存済み `config.json` の再実行が exit 0
- `run_experiment.py --help` のフラグが C++ CLI（`--output` / `--gps-output` / `--estimator-output` を除き、これらは強制）と一致
- 2 つの README に未記載のフラグ・セクション・テストがない
- `cmake --preset debug && cmake --build --preset debug --parallel && ctest --preset debug` が従来どおりパス（C++ 側は未変更のため回帰なし）
