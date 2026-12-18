# run_experiment.py Integrator フラグ 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** `script/run_experiment.py` に `--simulator-integrator` / `--estimator-integrator` フラグを追加し、C++ CLI と対応させるとともに、保存される `config.json` に積分手法を記録する。

**Architecture:** ランナーの確立済みフラグパターン（argparse `choices` → `build_effective_config` マッピング → `build_command` 素通し）を踏襲する。`DEFAULT_CONFIG` に C++ 既定と一致する integrator キー（simulator `exact`、estimator `rk4`）を追加し、保存設定が実際に使った積分手法を自己記述するようにする。kf+exact の組み合わせ検証は Python 側で行わない — C++ の `validate_experiment_config` が所有し、ランナーは stderr と exit code を伝播するだけ。

**Tech Stack:** Python 3.10+（uv スクリプトプロジェクト）、pytest

**Spec:** なし。`source/main.cpp`（`print_usage`）、`library/config.cpp`（`validate_experiment_config`、520–555 行目: integrator 値検査と kf+exact 拒否は estimator の enabled に関係なく実行される）、`include/robot_simulator_state_estimation/config.hpp`（スキーマ注释）の調査知見に基づく。その旨を実行時の ledger に残す。

## Global Constraints

- Python ≥ 3.10。`script/` は uv スクリプトプロジェクト。スクリプト実行は `cd script && uv run ...`
- C++ 側の挙動・インターフェースは変更しない
- コミットメッセージは `[add] / [fix] / [update] / [remove] 英文説明.` 形式（動詞原形・末尾ピリオド。Conventional Commits 接頭辞は使わない）
- 許可する Integrator 値は `"euler"` / `"rk4"` / `"exact"` の 3 つのみ（argparse `choices` で強制）
- kf+exact の組み合わせは Python 側で検証しない（C++ の `validate_experiment_config` が所有。ランナーは stderr と exit code を伝播する）
- エンドツーエンド検証には `build/debug/source/robot_simulator_state_estimation` を使う（未ビルドなら `cmake --preset debug && cmake --build --preset debug --parallel`）

## Review Focus

- **kf+exact は Python 側で塞がず、C++ 検証経由で失敗しなければならない**: ランナーが組み合わせを事前検証すると C++ の検証ロジックと乖離する。C++ エラー（`estimator.integrator 'exact' is incompatible with estimator.type 'kf'`）が exit code 付きでユーザーに到達すること → Task 1 Step 5（E2E）が所有
- **保存される config.json は実際に使った積分手法を記録しなければならない**（明示フラグ・既定の両方）: 記録されないと再実行が C++ 側既定変更の影響を黙って受ける → Task 1 Step 1 のテスト（既定値テスト・マッピングテスト）と Step 5 の再実行が所有
- **保存済み config.json の再実行が成立すること**: integrator キーは C++ スキーマで有効なキーであること（未知キーは拒否される）→ Task 1 Step 5（replay）が所有
- **DEFAULT_CONFIG の既定は C++ 既定と一致しなければならない**（simulator `exact` / estimator `rk4`）: 一致しないとランナー経由の保存設定が C++ 直実行と比べて黙って挙動を変える → Task 1 Step 1 の `test_default_config_matches_cpp_defaults` が所有

---

### Task 1: ランナーフラグ（argparse + DEFAULT_CONFIG + マッピング + 素通し）

**Files:**
- Modify: `script/run_experiment.py`
- Test: `script/test_run_experiment.py`

**Interfaces:**
- Consumes: なし（先行タスクなし）
- Produces: argparse 引数 `--simulator-integrator` / `--estimator-integrator`（`choices=["euler", "rk4", "exact"]`）、`DEFAULT_CONFIG["simulator"]["integrator"] == "exact"`・`DEFAULT_CONFIG["estimator"]["integrator"] == "rk4"`、`build_effective_config` / `build_command` のマッピング。Task 2 の README が本フラグ一覧を参照する。

- [ ] **Step 1: 失敗するテストを書く**

`script/test_run_experiment.py` に以下を追加・修正する:

1. `make_args` の base dict に `simulator_integrator=None`（`seed=None` の直後）と `estimator_integrator=None`（`estimator_type=None` の直後）を追加する。

2. `test_default_config_matches_cpp_defaults` の先頭に追加:

```python
    sim = cfg["simulator"]
    assert sim["integrator"] == "exact"
```

`assert est["type"] == "ekf"` の直後に追加:

```python
    assert est["integrator"] == "rk4"
```

3. 新規テスト:

```python
def test_integrator_defaults_reach_saved_config():
    # No integrator flags: the saved config records the C++ defaults
    # explicitly, so a re-run is not affected by future C++ default changes.
    cfg = run_experiment.build_effective_config(make_args())
    assert cfg["simulator"]["integrator"] == "exact"
    assert cfg["estimator"]["integrator"] == "rk4"
```

4. `_NEW_FLAG_PAIRS` の末尾に追加:

```python
    ("--simulator-integrator", "euler"),
    ("--estimator-integrator", "euler"),
```

`_NEW_FLAG_OVERRIDES` の末尾に追加:

```python
    simulator_integrator="euler",
    estimator_integrator="euler",
```

（両方 `euler` を使う理由: overrides に `estimator_type="kf"` があるため。kf+exact は無効組み合わせだが、kf+euler は有効。）

5. `test_build_effective_config_maps_new_overrides` の先頭に追加:

```python
    assert cfg["simulator"]["integrator"] == "euler"
```

`assert est["type"] == "kf"` の直後に追加:

```python
    assert est["integrator"] == "euler"
```

- [ ] **Step 2: テストを実行して RED を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: FAIL（`KeyError: 'integrator'`、コマンドへのフラグ欠落）

- [ ] **Step 3: 実装する**

1. `DEFAULT_CONFIG` — simulator セクションの `"seed": 42,` の直後に `"integrator": "exact",` を追加。estimator セクションの `"type": "ekf",` の直後に `"integrator": "rk4",` を追加（`config.hpp` のスキーマ注释のキー順に合わせる）。

2. argparse（`main()` 内）— `--seed` の直後に追加:

```python
    parser.add_argument("--simulator-integrator", choices=["euler", "rk4", "exact"],
                        help="True-trajectory integrator")
```

`--estimator-type` の直後に追加:

```python
    parser.add_argument("--estimator-integrator", choices=["euler", "rk4", "exact"],
                        help="Filter integrator")
```

3. `build_effective_config` — `seed` の上書き（`sim["seed"] = args.seed`）の直後に追加:

```python
    if args.simulator_integrator is not None:
        sim["integrator"] = args.simulator_integrator
```

`estimator_type` の上書きの直後に追加:

```python
    if args.estimator_integrator is not None:
        est["integrator"] = args.estimator_integrator
```

4. `build_command` — `--seed` の素通しの直後に追加:

```python
    if args.simulator_integrator is not None:
        cmd.extend(["--simulator-integrator", args.simulator_integrator])
```

`--estimator-type` の素通しの直後に追加:

```python
    if args.estimator_integrator is not None:
        cmd.extend(["--estimator-integrator", args.estimator_integrator])
```

- [ ] **Step 4: テストを実行して GREEN を確認する**

Run: `cd script && uv run pytest test_run_experiment.py -v`
Expected: PASS（既存テストも green のまま）

- [ ] **Step 5: エンドツーエンド検証する**（出力は `/tmp/opencode` へ）

```bash
cd script
# 既定: config.json が C++ 既定を記録する
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify3 --duration 1
# Expected: exit 0。config.json に simulator.integrator == "exact"、estimator.integrator == "rk4"

# 明示フラグ: 記録され実行が成功する（ekf+exact は許可組み合わせ）
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify3 --duration 1 \
    --simulator-integrator euler --estimator on --estimator-integrator exact
# Expected: exit 0。config.json に "euler" / "exact"

# 保存済み config をバイナリへ直接渡して再実行（リポジトリルートから実行。出力先は /tmp へ）
cd ..
./build/debug/source/robot_simulator_state_estimation \
    --config /tmp/opencode/rse-verify3/<2番目の実行のタイムスタンプ>/config.json \
    --output /tmp/opencode/rse-verify3/replay.csv \
    --gps-output /tmp/opencode/rse-verify3/replay_gps.csv \
    --estimator-output /tmp/opencode/rse-verify3/replay_est.csv
# Expected: exit 0
cd script

# kf+exact: C++ 検証エラーが伝播する（ランナーは非ゼロ終了）
uv run run_experiment.py --runs-dir /tmp/opencode/rse-verify3 --duration 1 \
    --estimator on --estimator-type kf --estimator-integrator exact
# Expected: 非ゼロ exit。stderr に "estimator.integrator 'exact' is incompatible"

# 不正値は argparse で早期失敗する
uv run run_experiment.py --simulator-integrator midpoint
# Expected: argparse エラー（exit 2）、"invalid choice"
```

- [ ] **Step 6: コミットする**

```bash
git add script/run_experiment.py script/test_run_experiment.py
git commit -m "[add] Support --simulator-integrator and --estimator-integrator in run_experiment.py."
```

### Task 2: script/README.md 同期

**Files:**
- Modify: `script/README.md`

**Interfaces:**
- Consumes: Task 1 のフラグ一覧（Task 1 完了が前提）
- Produces: なし

- [ ] **Step 1: オプション表に 2 行を追加する**

`--seed` 行の直後に追加:

```markdown
| `--simulator-integrator` | 真の軌跡の積分手法 (`euler` / `rk4` / `exact`、既定: `exact`) |
```

`--estimator-type` 行の直後に追加:

```markdown
| `--estimator-integrator` | 推定器の積分手法 (`euler` / `rk4` / `exact`、既定: `rk4`。`--estimator-type kf` 時は `exact` 不可) |
```

- [ ] **Step 2: 検証する**

オプション表を `cd script && uv run run_experiment.py --help` の出力と 1 行ずつ突き合わせ、欠落・誤った記載がないことを確認する。

- [ ] **Step 3: コミットする**

```bash
git add script/README.md
git commit -m "[update] Document the integrator flags in script README."
```

---

## 完了条件

- `cd script && uv run pytest test_run_experiment.py -v` が全パス
- Task 1 Step 5 の全 E2E シナリオが期待どおり（kf+exact のエラー伝播を含む）
- `script/README.md` に未記載のフラグがない
- C++ 側は未変更のため `ctest --preset debug` が従来どおりパス（回帰なし）