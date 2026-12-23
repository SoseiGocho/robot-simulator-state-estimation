# エンコーダ引数同期とドキュメント現状追従 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。
> レビュー委譲は Task 5 が AGENTS.md に明文化する慣行（タスク毎 = explorer、ブランチ全体 = oracle）だが、Task 1 からこの慣行を適用し、Task 5 の完了を待たない。

**Goal:** エンコーダセンサ／オドメトリ融合機能（PR #17・#18）の CLI 引数（`--robot-*`・`--encoders*`）実験タスクランナーへ同期し、あわせて README・script/README・AGENTS.md を現状追従し、不要になった SDD ワークスペースを削除する。

**Architecture:** C++ 側の変更は無い。`script/run_experiment.py` は既存の「DEFAULT_CONFIG ← ベース設定 ← CLI 上書き」構造に robot／encoders セクションとフラグを追加するだけ（GPS と同じパターン）。ドキュメントは CLI の `--help` と `config.hpp` のスキーマコメントを権威として追従する。

**Tech Stack:** Python 3.10+（uv スクリプトプロジェクト、pytest）、Markdown。C++ 変更なし。

**Spec:** なし。起点は `document/plan/2026-12-22-encoder-sensor.md`（:48）と `document/plan/2026-12-22-encoder-odometry.md`（:53）の「スコープ外（別途）」記載（`script/run_experiment.py` への反映は別途）と、2026-12-23 のユーザー指示。spec 無しの判断は暫定扱いとし、実行時の ledger に残すこと。

## Global Constraints

- コミットメッセージは `[接頭辞] 英文の説明.` 形式（`[add]` / `[fix]` / `[update]` / `[remove]`、動詞原形、末尾ピリオド）。Conventional Commits は使わない。
- C++ コードは変更しない。ビルド／テストは既存の preset 規約（`cmake --preset debug` 等）に従うが、本計画では実行しない（pytest のみ）。
- Python テストは `cd script && uv run pytest test_run_experiment.py`（uv プロジェクト、dev group に pytest）。
- `DEFAULT_CONFIG` の値は C++ 既定値と完全一致させる: `RobotConfig`（config.hpp:29-33: `wheel_radius` 0.05、`track_width` 0.30、`counts_per_revolution` 500）、`EncoderSensorConfig`（config.hpp:38-42: `enabled` true、`period` 0.02、出力 csv / `encoders.csv`）。
- 新フラグは `source/main.cpp:334-366` の CLI と完全一致: `--robot-wheel-radius`、`--robot-track-width`、`--robot-counts-per-revolution`（いずれも double 値）、`--encoders`（on/off）、`--encoders-period`（double）、`--encoders-out`（csv/none）。`--encoders-output` はパスオプションでありランナーのフラグではない（`--output` と同じく実行ディレクトリへ強制）。
- 既存不変条件を維持すること: estimator の `r_x` / `r_y` は未指定時にキーが存在しない（「未設定 = GPS ノイズ共分散から導出」）。GPS ノイズの prune 逻辑も変更しない。
- ドキュメントは日本語・既存の文体（です／ます調、表形式）に合わせる。
- `.superpowers/` は git 管理外（ルート `.gitignore` のホワイトリストに含まれない）。SDD ワークスペースの削除は git の変更を生じない。
- 各タスクは個別にコミットする（Task 3 のみコミットなし）。
- 本計画は新規ファイルを追加しない（計画書自身は本計画のコミット時に `document/plan/.gitignore` へホワイトリスト追記済み）。

## Review Focus

- `DEFAULT_CONFIG` の robot／encoders 値が C++ 既定値から乖離する（typo → 保存 config の再実行時に無言の挙動変更）。→ Task 1 の `test_default_config_matches_cpp_defaults` 拡張で config.hpp:29-42 の値をそのまま固定。
- 保存される `config.json` が C++ パーサで再実行できない（キー名は config.hpp:120-150 のスキーマと完全一致が必要。未知のキーは拒否）。→ Task 1 のマッピングテストが正確なキー名（`wheel_radius` / `track_width` / `counts_per_revolution` / `enabled` / `period` / `output.format`）をアサート。
- encoders オフの実行で `--encoders-output` を強制しても壊れないこと（CLI はフラグを無条件登録するため、`--metrics-output` と同じ前例が成立する。metrics Task 5 レビューで検証済み）。→ Task 1 の強制出力テストが引数無関係に存在をアサート。
- README / script/README の既定値・フラグ名が CLI `--help` と乖離する。→ 本計画が表の行を `--help` と config.hpp の値から一字一句固定。レビュアーは `--help` 出力と突合すること（Task 2・4）。
- AGENTS.md のレビュー規則が実際の SDD 慣行と乖離する。→ 規則は既存 ledger の慣行（metrics・encoder-odometry の progress.md: タスク毎 explorer・最終 oracle）の明文化。レビュアーは文言がユーザー指示（explorer 委譲・oracle 委譲・Critical/Important/Minor 及びフォローアップ項目ゼロの時のみ削除許可）と一致することを検証（Task 5）。

---

### Task 1: `run_experiment.py` の robot／encoders 引数対応（TDD）

**Files:**
- Modify: `script/run_experiment.py`
- Test: `script/test_run_experiment.py`

**Interfaces:**
- Consumes: C++ CLI フラグと既定値（`source/main.cpp:334-366`、`include/robot_simulator_state_estimation/config.hpp:29-42,120-150`）。ランナー既存構造（`DEFAULT_CONFIG`、`build_effective_config`、`build_command`、テストヘルパ `make_args` / `_NEW_FLAG_PAIRS` / `_NEW_FLAG_OVERRIDES` / `_has_pair`）。
- Produces: argparse dest `robot_wheel_radius` / `robot_track_width` / `robot_counts_per_revolution` / `encoders` / `encoders_period` / `encoders_out`。`DEFAULT_CONFIG["robot"]` と `DEFAULT_CONFIG["sensors"]["encoders"]`。コマンドへの `--encoders-output <run_dir>/encoders.csv` 強制付与。Task 2 のドキュメントが参照するフラグ集合。

- [ ] **Step 1: 失敗するテストを書く（`script/test_run_experiment.py`）**

`make_args` の base dict で `gps_out=None,` の直後に追加:

```python
                robot_wheel_radius=None, robot_track_width=None,
                robot_counts_per_revolution=None,
                encoders=None, encoders_period=None, encoders_out=None,
```

`_NEW_FLAG_PAIRS` の末尾（`("--estimator-integrator", "euler"),` の後）に追加:

```python
    ("--robot-wheel-radius", "0.04"),
    ("--robot-track-width", "0.35"),
    ("--robot-counts-per-revolution", "600"),
    ("--encoders", "off"),
    ("--encoders-period", "0.05"),
    ("--encoders-out", "none"),
```

`_NEW_FLAG_OVERRIDES` の末尾（`estimator_integrator="euler",` の後）に追加:

```python
    robot_wheel_radius=0.04,
    robot_track_width=0.35,
    robot_counts_per_revolution=600.0,
    encoders="off",
    encoders_period=0.05,
    encoders_out="none",
```

`test_default_config_matches_cpp_defaults` の `metrics = cfg["metrics"]` ブロックの直前に追加:

```python
    robot = cfg["robot"]
    assert robot["wheel_radius"] == 0.05
    assert robot["track_width"] == 0.30
    assert robot["counts_per_revolution"] == 500

    enc = cfg["sensors"]["encoders"]
    assert enc["enabled"] is True
    assert enc["period"] == 0.02
    assert enc["output"]["format"] == "csv"
    assert enc["output"]["path"] == "encoders.csv"
```

`test_build_effective_config_maps_new_overrides` の `assert cfg["metrics"]["format"] == "none"` の直前に追加:

```python
    robot = cfg["robot"]
    assert robot["wheel_radius"] == 0.04
    assert robot["track_width"] == 0.35
    assert robot["counts_per_revolution"] == 600.0

    enc = cfg["sensors"]["encoders"]
    assert enc["enabled"] is False
    assert enc["period"] == 0.05
    assert enc["output"]["format"] == "none"
```

新規テスト関数（`test_build_command_forces_metrics_output_into_run_dir` の後に追加）:

```python
def test_build_command_forces_encoders_output_into_run_dir():
    # --encoders-output is not a runner flag; the command always forces it
    # into the run directory, like --output, --gps-output, --estimator-output
    # and --metrics-output.
    cmd = run_experiment.build_command(Path("/bin/true"), make_args(),
                                       Path("/tmp/run"))
    assert _has_pair(cmd, "--encoders-output", "/tmp/run/encoders.csv")
```

- [ ] **Step 2: テストを実行して RED を確認する**

Run: `cd script && uv sync && uv run pytest test_run_experiment.py`
Expected: FAIL — 4 件失敗（`test_build_command_passes_new_flags_only_when_given` は新フラグ欠落、`test_default_config_matches_cpp_defaults` / `test_build_effective_config_maps_new_overrides` は `KeyError: 'robot'`、`test_build_command_forces_encoders_output_into_run_dir` はペア欠落）。残り 13 件は PASS。

- [ ] **Step 3: `script/run_experiment.py` を実装する**

(1) モジュール docstring（2-10 行目）の "The simulator's trajectory CSV, GPS observation CSV, and (when the estimator is enabled) estimate CSV and metrics CSV are written" を "The simulator's trajectory CSV, GPS observation CSV, encoder observation CSV, and (when the estimator is enabled) estimate CSV and metrics CSV are written" に更新する。

(2) `DEFAULT_CONFIG` で `"process_noise"` ブロックと `"sensors"` ブロックの間に挿入:

```python
    "robot": {
        "wheel_radius": 0.05,
        "track_width": 0.30,
        "counts_per_revolution": 500,
    },
```

(3) `DEFAULT_CONFIG["sensors"]` 内で `"gps"` ブロック（閉じ `}` は既にカンマ付き）の直後に挿入:

```python
        "encoders": {
            "enabled": True,
            "period": 0.02,
            "output": {
                "format": "csv",
                "path": "encoders.csv",
            },
        },
```

(4) `main()` の argparse で `--gps-out` 引数と `--estimator` 引数の間に追加:

```python
    parser.add_argument("--robot-wheel-radius", type=float,
                        help="Wheel radius [m]")
    parser.add_argument("--robot-track-width", type=float,
                        help="Track width (distance between wheels) [m]")
    parser.add_argument("--robot-counts-per-revolution", type=float,
                        help="Encoder resolution [counts/rev]")
    parser.add_argument("--encoders", choices=["on", "off"],
                        help="Simulate wheel encoder sensor")
    parser.add_argument("--encoders-period", type=float,
                        help="Encoder sampling period [s]")
    parser.add_argument("--encoders-out", choices=["csv", "none"],
                        help="Write encoder CSV output")
```

(5) `build_effective_config` で GPS の `gps_out` ブロックと estimator の `est = config.setdefault("estimator", {})` の間に追加（既存の `if args.X is not None:` パターンに従う）:

```python
    robot = config.setdefault("robot", {})
    if args.robot_wheel_radius is not None:
        robot["wheel_radius"] = args.robot_wheel_radius
    if args.robot_track_width is not None:
        robot["track_width"] = args.robot_track_width
    if args.robot_counts_per_revolution is not None:
        robot["counts_per_revolution"] = args.robot_counts_per_revolution

    encoders = config.setdefault("sensors", {}).setdefault("encoders", {})
    if args.encoders is not None:
        encoders["enabled"] = args.encoders == "on"
    if args.encoders_period is not None:
        encoders["period"] = args.encoders_period
    enc_out = encoders.setdefault("output", {})
    if args.encoders_out is not None:
        enc_out["format"] = args.encoders_out
```

(6) `build_command` で `--gps-out` の転送と `--estimator` の転送の間に追加（既存パターン従う）:

```python
    if args.robot_wheel_radius is not None:
        cmd.extend(["--robot-wheel-radius", str(args.robot_wheel_radius)])
    if args.robot_track_width is not None:
        cmd.extend(["--robot-track-width", str(args.robot_track_width)])
    if args.robot_counts_per_revolution is not None:
        cmd.extend(["--robot-counts-per-revolution",
                    str(args.robot_counts_per_revolution)])
    if args.encoders:
        cmd.extend(["--encoders", args.encoders])
    if args.encoders_period is not None:
        cmd.extend(["--encoders-period", str(args.encoders_period)])
    if args.encoders_out is not None:
        cmd.extend(["--encoders-out", args.encoders_out])
```

(7) `build_command` 末尾の強制出力ブロックで `--gps-output` の行（324 行付近）の直後に追加。既存のコメントスタイルに合わせ、1 行の why コメントを付ける（例: `# Encoder output path is not a runner flag; force it like the ones above.`）:

```python
    cmd.extend(["--encoders-output", str(run_dir / "encoders.csv")])
```

- [ ] **Step 4: テストを実行して GREEN を確認する**

Run: `cd script && uv run pytest test_run_experiment.py`
Expected: PASS — 17 passed（既存 16 + 新規 1）。

- [ ] **Step 5: コミットする**

```bash
git add script/run_experiment.py script/test_run_experiment.py
git commit -m "[update] Sync robot and encoder flags into experiment runner."
```

### Task 2: `script/README.md` の追従

**Files:**
- Modify: `script/README.md`

**Interfaces:**
- Consumes: Task 1 が追加したランナーのフラグ集合（`--robot-wheel-radius` / `--robot-track-width` / `--robot-counts-per-revolution` / `--encoders` / `--encoders-period` / `--encoders-out`）と強制出力パス `--encoders-output`。
- Produces: なし（ドキュメント）。

- [ ] **Step 1: 成果物表に `encoders.csv` の行を追加する**

「実験タスクランナー」節の成果物表で `gps.csv` の行の直後に追加（ヘッダは `library/csv_writer.cpp:54` の値）:

```markdown
| `encoders.csv` | エンコーダ観測値（エンコーダが有効かつ `--encoders-out csv` の時に書き込まれる。`time,delta_counts_left,delta_counts_right`） |
```

- [ ] **Step 2: オプション表に新フラグの行を追加する**

オプション表で `--gps-out` の行の直後に追加:

```markdown
| `--robot-wheel-radius` | 車輪半径 [m] |
| `--robot-track-width` | トレッド幅（車輪間距離）[m] |
| `--robot-counts-per-revolution` | エンコーダ分解能 [counts/rev] |
| `--encoders` | ホイールエンコーダセンサ (`on` / `off`) |
| `--encoders-period` | エンコーダ観測間隔 [s] |
| `--encoders-out` | エンコーダ観測の出力形式 (`csv` / `none`) |
```

- [ ] **Step 3: 強制出力パスの注記を更新する**

「出力パス（`--output` / `--gps-output` / `--estimator-output` / `--metrics-output`）はランナーが実行ディレクトリへ強制します。」を以下に置換:

```markdown
出力パス（`--output` / `--gps-output` / `--encoders-output` / `--estimator-output` / `--metrics-output`）はランナーが実行ディレクトリへ強制します。
```

- [ ] **Step 4: 自己確認してコミットする**

Run: `grep -c 'robot-wheel-radius\|encoders-period\|encoders.csv' script/README.md`
Expected: 3 以上のヒット（表・注記のいずれかに存在）。
```bash
git add script/README.md
git commit -m "[update] Document robot and encoder flags in script README."
```

### Task 3: 不要になった SDD ワークスペースの削除

**Files:**
- Delete: `.superpowers/sdd/2026-12-10-spike-noise/`
- Delete: `.superpowers/sdd/2026-12-13-kinematics-integrator/`
- Delete: `.superpowers/sdd/2026-12-21-metrics/`
- Delete: `.superpowers/sdd/2026-12-22-encoder-odometry/`

**Interfaces:**
- Consumes / Produces: なし（git 管理外のローカルファイルのみ）。

根拠: 4 つのワークスペースはすべて main にマージ済み機能（スパイクノイズ、kinematics/integrator 移行、metrics、encoder-odometry = PR #17/#18）の SDD 実行記録であり、工程は完了している。各 progress.md に残る deferred Minor は装飾レベル（末尾改行・コメント wording・テスト境界値）で、コードへの影響はない。

2026-12-23 のユーザー決定（本計画の前提）:
- `2026-12-22-encoder-odometry` の最終レビューは oracle の代わりに explorer agent で実施されており、レビュー済みとして扱う。
- Item 5 の新規則（Critical/Important/Minor の全ておよびフォローアップ項目がない場合に限り削除許可）は遡及適用しない。したがって削除対象は 4 件すべて。

`.superpowers/sdd/.gitignore`（内容 `*`）は今後の SDD 実行用に残す。

- [ ] **Step 1: ワークスペースディレクトリを削除する**

```bash
rm -rf .superpowers/sdd/2026-12-10-spike-noise \
       .superpowers/sdd/2026-12-13-kinematics-integrator \
       .superpowers/sdd/2026-12-21-metrics \
       .superpowers/sdd/2026-12-22-encoder-odometry
```

- [ ] **Step 2: 削除を検証する（コミットなし）**

Run: `ls .superpowers/sdd/ && git status --porcelain`
Expected: `.gitignore` のみ残る。`git status --porcelain` は空（`.superpowers/` は git 管理外のため変更なし）。

### Task 4: `README.md`（ルート）の現状追従

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: CLI `--help` の出力（`source/main.cpp` の `print_usage`）と `config.hpp:93-170` のスキーマコメント（既定値の権威）。Task 1〜3 の完了は不要だが、本タスクはそれらの機能説明と整合する。
- Produces: なし（ドキュメント）。

- [ ] **Step 1: CLI 表に robot／encoders／metrics の行を追加する**

「CLI の利用」節の表で `--gps-output` の行の直後に追加:

```markdown
| `--robot-wheel-radius` | 車輪半径 [m] | `0.05` |
| `--robot-track-width` | トレッド幅（車輪間距離）[m] | `0.30` |
| `--robot-counts-per-revolution` | エンコーダ分解能 [counts/rev] | `500` |
| `--encoders` | ホイールエンコーダセンサ (`on` / `off`) | `on` |
| `--encoders-period` | エンコーダ観測間隔 [s] | `0.02` |
| `--encoders-out` | エンコーダ観測の出力形式 (`csv` / `none`) | `csv` |
| `--encoders-output` | エンコーダ観測 CSV のパス | `encoders.csv` |
```

`--estimator-output` の行の直後に追加:

```markdown
| `--metrics-out` | 推定誤差指標の出力形式 (`csv` / `none`) | `csv` |
| `--metrics-output` | 指標 CSV のパス | `metrics.csv` |
```

- [ ] **Step 2: 設定ファイル節のスキーマ JSON を追従する**

「設定ファイル」節の JSON ブロックに 3 箇所を挿入（順序は config.hpp のスキーマコメントに従う）:

(1) `"output"` ブロックの直後に:

```json
  "metrics": {
    "format": "csv",
    "path": "metrics.csv"
  },
```

(2) `"process_noise"` ブロックの直後（`"sensors"` の前）に:

```json
  "robot": {
    "wheel_radius": 0.05,
    "track_width": 0.30,
    "counts_per_revolution": 500
  },
```

(3) `"sensors"` 内で `"gps"` ブロックの閉じ `}` にカンマを付け、続けて:

```json
    "encoders": {
      "enabled": true,
      "period": 0.02,
      "output": {
        "format": "csv",
        "path": "encoders.csv"
      }
    }
```

- [ ] **Step 3: 検証ルールの注記を追加する**

「設定ファイル」節末尾の注記群（`estimator.r_x` / `r_y` の説明の直後）に追加:

```markdown
`robot` の各パラメータと `sensors.encoders.period` は正の値でなければなりません。
状態推定器とエンコーダの両方が有効なとき、予測共分散 Q はエンコーダ量子化由来の制御ノイズ項（G・Σ_u・Gᵀ）が追加されます。Σ_u はロボットパラメータ・エンコーダ観測間隔・`dt` から導かれ、設定ファイルでは指定できません。
```

- [ ] **Step 4: 概要・実装状況・構造表の本文を追従する**

(1) 「概要」節で GPS センサの段落（「GPS 位置センサをシミュレートし〜」）の直後に追加:

```markdown
ホイールエンコーダセンサをシミュレートし、観測値（量子化されたホイールティック増分）を専用の CSV（`time,delta_counts_left,delta_counts_right`）に記録できます。状態推定器とエンコーダの両方が有効なときは、ホイールオドメトリが推定器の予測に融合されます。
```

(2) 同じく「プロセスノイズを有効にすると〜」の段落の末尾（「〜ロボットの状態を推定します。」の後）に追加:

```markdown
推定器が有効なときは推定誤差指標（位置誤差 `distance`・方位誤差 `theta_error`）も計算され、CSV に出力できます。
```

(3) 「現状は C++ コア（シミュレーター、CLI、状態推定器、プロセスノイズ）と軌跡の可視化用 Python ツールが実装済みです。」を以下に置換:

```markdown
現状は C++ コア（シミュレーター、CLI、状態推定器、プロセスノイズ、推定誤差指標、ホイールエンコーダセンサとオドメトリ融合）と軌跡の可視化用 Python ツールが実装済みです。
```

(4) 「構造」表の `test/` 行を以下に置換（テスト項目の列挙終了）:

```markdown
| `test/` | テスト（Google Test） |
```

- [ ] **Step 5: 自己確認してコミットする**

Run: `grep -c 'robot-wheel-radius\|encoders-period\|metrics-out\|delta_counts_left' README.md && grep -n 'test_eigen_smoke' README.md; true`
Expected: 1 番目の grep が 4 以上のヒット。2 番目の grep はヒットなし（テスト列挙の消滅確認。exit 1 でも可）。
```bash
git add README.md
git commit -m "[update] Update README for metrics, encoders and odometry fusion."
```

### Task 5: `AGENTS.md` の現状追従とレビュー委譲規則の明文化

**Files:**
- Modify: `AGENTS.md`

**Interfaces:**
- Consumes: なし。
- Produces: 今後の全 SDD 実行が従うレビュー委譲規則（Task 1〜4 の実行自体もこの規則に従ってレビューされる）。

- [ ] **Step 1: プロジェクト節を現状追従する**

「## プロジェクト」節の段落（5 行目）の「現在はC++コア（シミュレーター・CLI・GPSセンサシミュレーション）と、軌跡の可視化用Pythonツールが実装済み。」を以下に置換:

```markdown
現在はC++コア（シミュレーター・CLI・状態推定器・プロセスノイズ・推定誤差指標・ホイールエンコーダセンサ・オドメトリ融合）と、軌跡の可視化用Pythonツールが実装済み。
```

同じ段落の「GPS位置センサは〜専用CSVに記録される。」の直後に追加:

```markdown
ホイールエンコーダセンサは観測間隔・出力有無を設定可能で、観測値（量子化されたホイールティック増分）は専用CSVに記録される。状態推定器とエンコーダの両方が有効なとき、ホイールオドメトリが推定器の予測に融合される。
```

- [ ] **Step 2: 「重要な制約・ハマりどころ」節の設定ファイル項目を追従する**

「## 重要な制約・ハマりどころ」節の「実験設定は JSON ファイル〜」項目の末尾（「`sensors.gps` セクションで GPS センサ（ON/OFF、観測間隔、ノイズの種類・パラメータ、出力）を設定する。」の後）に追加:

```markdown
`sensors.encoders` セクションでホイールエンコーダセンサ（ON/OFF、観測間隔、出力）、`robot` セクションでロボット物理パラメータ（車輪半径・トレッド幅・エンコーダ分解能）を設定する。
```

- [ ] **Step 3: 構造節のテスト列挙を終了する**

「## 構造（所有権・エントリポイント）」節の `- \`test/\` — テスト（現状 ...）。` 項目を以下に置換:

```markdown
- `test/` — テスト（Google Test）。
```

- [ ] **Step 4: SDD レビュー委譲規則を追加する**

「実装計画の運用:」の段落と「ADR の運用:」の段落の間に、以下の段落を挿入する:

```markdown
SDD 実行時のレビュー委譲: 実装計画を `subagent-driven-development` で実行するととき、各タスクの実装完了後は個別レビューを explorer agent へ委譲する（ブリーフと Global Constraints に対する diff の読み取り専用検証。指摘の報告のみで変更はしない）。全タスクの実装完了後は、ブランチ全体のレビューを oracle agent へ委譲する。全工程終了時の対応 SDD ワークスペース（`.superpowers/sdd/<計画名>/`）の削除は、レビューの Critical / Important / Minor の全ておよびフォローアップ項目がない場合に限り許可する。
```

- [ ] **Step 5: 自己確認してコミットする**

Run: `grep -n 'explorer agent\|oracle agent\|SDD ワークスペース' AGENTS.md && grep -c 'test_eigen_smoke' AGENTS.md; true`
Expected: 1 番目の grep が挿入段落 1 行を出力（1 行内に 3語すべてを含む。委譲規則の存在確認）。2 番目の grep はヒットなし（テスト列挙の消滅確認。exit 1 でも可）。
```bash
git add AGENTS.md
git commit -m "[update] Refresh AGENTS.md and codify SDD review delegation rules."
```