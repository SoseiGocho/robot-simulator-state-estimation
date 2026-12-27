# WASM バインディング フォローアップ 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** WASM バインディングブランチ（PR #21、main にマージ済み）のレビュー・フォローアップ項目を閉じる: `wasm_reset` がコアの semantic validation を再利用するようにし、WASM ビルドへの GoogleTest 混入を止め、CI に WASM カバレッジを追加し、パーサの非数値 duration 拒否をテストで pin し、README に `wasm_result` の O(n) コストを明記する。

**Architecture:** バインディング（C++）・ビルドシステム（CMake）・CI（YAML）・テスト（GoogleTest / Node）・ドキュメント（README）にまたがる 5 つの小さく独立した変更。新規モジュールは追加せず、各タスクは既存のネイティブ／WASM のビルド＋テスト経路で検証する。

**Tech Stack:** C++20、CMake（preset）、Emscripten / embind、nlohmann/json、GoogleTest、Node.js、GitHub Actions。

**Spec:** `document/architecture_decision_record/2026-12-25-wasm-binding.md`（Decision 3）。フォローアップ項目は wasm-binding ブランチの SDD 最終レビュー由来（`.superpowers/sdd/2026-12-25-wasm-binding/progress.md` の裁定 R6 / R7 / R14 / R15 / R16 / R18-5）。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）。
- CMake 3.21 以上。必ず preset（`debug` / `release` / `wasm`）を使う。`CMAKE_BUILD_TYPE` を手動指定しない。
- サブモジュール（Eigen3 / nlohmann_json / GoogleTest）は `third_party/` 配下。新規クローン時は `git submodule update --init` が必要。
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。本計画は新規ソース／テストファイルを作らないが、計画書自体を commit する際に `document/plan/.gitignore` へ `!/2026-12-27-wasm-followups.md` を追記する必要がある。
- コミット形式: `[add]` / `[fix]` / `[update]` / `[remove]` ＋ 英文の説明、動詞原形で始め、末尾にピリオド。Conventional Commits は使わない。
- ネイティブ: `cmake --preset debug` → `cmake --build --preset debug --parallel` → `ctest --preset debug`。WASM: `source $EMSDK/emsdk_env.sh` → `cmake --preset wasm` → `cmake --build --preset wasm-build`。Node テストはリポジトリルートから `node wasm/test/<name>.test.js`。
- `BUILD_TESTING` は debug / release preset で ON、wasm preset で OFF。
- ネイティブのテストターゲット名は `test_config`（ctest のテスト名も `test_config`）。

## Review Focus

どのタスクのテストにもカバーされず、ソフトウェアを使う人にとって最も噛みつきやすい失敗モード:

1. **WASM CI 環境の乖離（Task 3）:** `emscripten/emsdk` コンテナ内の cmake / node の版と `EMSDK` パスが、ローカルの preset が期待するものと異なる可能性。リポジトリ内のテストではカバーできない。→ Task 3 Step 2 でローカルのコンテナ実行によりジョブのコマンドを事前検証し、push 後の初回 CI 実行を権威あるチェックとする。
2. **gtest ガードによるネイティブテストの誤 disable（Task 2）:** `if(BUILD_TESTING)` ガードが、BUILD_TESTING=ON のときに `test/` のビルドを妨げてはならない。→ Task 2 Step 2（`ctest --preset debug` が 18/18 のまま）でカバー。
3. **validate の過剰拒否（Task 1）:** `validate_experiment_config` が、WebUI で有効な config の形を誤って拒否してはならない。→ 変更後も reset.test.js の既存有効 config テストが通ることでカバー（Task 1 Step 4）。

## 重要な設計判断（レビュー時に確認されたい点）

1. **Task 1 は「`wasm_reset` で `validate_experiment_config` を呼ぶ」を選ぶ**（代替: ADR を改訂して限界を明記）。理由: これにより ADR Decision 3 の「検証を丸ごと再利用」が真になり、R14（Important）と R15（minor）の両方が単一の変更で解消する。さらに validate を `runner_storage()` の前に置くことで、R18(1) の「failed reset 後の half-initialized runner」も実質塞がる（不正 config が runner に到達しない）。
2. **Task 3 は「CI ジョブ（`container: emscripten/emsdk`）」を選ぶ**（代替: 手動テストスクリプトの文書化）。理由: WebUI を控えた wasm バインディングへの回帰を自動検出できる。コスト: コンテナ画像の pull と CI 時間。ローカルのコンテナ実行で環境差異を事前確認する。
3. **Task 4 は GREEN 開始の pin テスト**（RED フェーズなし）。理由: R6 の裁定どおり挙動は構成上変わしておらず、テストは回帰防止のみを目的とする。
4. **ADR の編集は不要:** Task 1 の修正で Decision 3 が正確になるため、R15 は同一の変更で解消される。計画は AGENTS.md 慣習に従い `document/plan/2026-12-27-wasm-followups.md` に置く（writing-plans スキルの既定 `docs/superpowers/plans/` より優先）。

---

### Task 1: `wasm_reset` で config の semantic validation を実行する（R14 / R15）

**Files:**
- Modify: `wasm/binding.cpp`
- Test: `wasm/test/reset.test.js`

**Interfaces:**
- Consumes: `bool robot_simulator_state_estimation::validate_experiment_config(const ExperimentConfig&, std::string&)`（config.hpp L208。experiment_runner.hpp の include 連鎖経由で既に到達可能 — binding.cpp は同一ヘッダの `parse_experiment_config_json` を既に呼んでいる）。
- Produces: `wasm_reset` が、パースは通るが semantic validation に失敗する config（例: `duration <= 0`）に対して、runner に触れる前に検証器のメッセージ付き `std::runtime_error` を投げる。ADR Decision 3 が正確になり、ADR の編集は不要になる。

- [ ] **Step 1: 失敗するテストを書く（Node）**

`wasm/test/reset.test.js` の `.then()` ブロック内、既存の unknown-key throws テスト（L62-68）の直後・`console.log("RESET_OK")`（L70）の前に追加する:

```js
// Config that parses but fails semantic validation (negative duration) →
// wasm_reset throws with the validator's message (R14 follow-up: the input
// path must reuse validate_experiment_config, not just the parser).
assert.throws(
    () => Module.wasm_reset(JSON.stringify({
        simulator: { dt: 0.05, duration: -1.0, seed: 42,
                     initial_state: { x: 1.0, y: 2.0, theta: 0.0 } },
        sensors: { gps: { enabled: true, period: 0.1 }, encoders: { enabled: false } },
        estimator: { enabled: true, type: "ekf" }
    })),
    /simulator\.duration must be positive/
);
```

注: この config はファイル冒頭の有効な `config`（L4-12）と `duration: -1.0` 以外同一なので、無効なフィールドは duration のみ。検証器の正確なメッセージは `"simulator.duration must be positive"`（config.cpp L596）。

- [ ] **Step 2: WASM をビルドして RED を確認する**

Run: `source $EMSDK/emsdk_env.sh && cmake --preset wasm && cmake --build --preset wasm-build --parallel && node wasm/test/reset.test.js`
Expected: FAIL — `assert.throws` が「関数がスローしなかった」を報告する。現状の `wasm_reset` はパースのみを行い、`ExperimentRunner::reset`→`initialize` は `dt <= 0` だけをガードして duration をガードしないため、負の duration は黙って受理され（R14: "immediate bounded termination"）、JS に例外が届かない。

- [ ] **Step 3: `wasm/binding.cpp` に実装する**

`wasm_reset`（L76-85）の parse 失敗時の `throw` ブロック（L79-81）の直後・`auto& runner = runner_storage();`（L82）の前に追加する:

```cpp
if (!robot_simulator_state_estimation::validate_experiment_config(config, error)) {
    throw std::runtime_error(error);
}
```

既存の `parse_experiment_config_json` 呼び出し（L79）と同じ書式に合わせ、修飾名を使う。`runner_storage()` の前に置くことで R18(1) の half-initialized runner 状態も回避する。新規 `#include` は不要（config.hpp は既に到達可能で、`validate_experiment_config` は同ヘッダ L208 で宣言済み）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset wasm-build --parallel && node wasm/test/reset.test.js && node wasm/test/harness.test.js && node wasm/test/step_result.test.js`
Expected: PASS（`RESET_OK`）— 新規 throws テストが通り、既存の reset テストもすべて通る（それらの config は有効で影響を受けない）。

- [ ] **Step 5: コミットする**

```bash
git add wasm/binding.cpp wasm/test/reset.test.js
git commit -m "[fix] Validate experiment config in wasm_reset before building the runner."
```

ledger に記録: R14 / R15 は本変更で解消。ADR の編集は不要（Decision 3 が正確になる）。

---

### Task 2: GoogleTest を `BUILD_TESTING` でガードする（R7）

**Files:**
- Modify: `third_party/CMakeLists.txt`

**Interfaces:**
- Consumes: `BUILD_TESTING`（debug / release preset で ON、wasm preset で OFF。root CMakeLists は既に `test/` を `if(BUILD_TESTING)` でガード済み、L22-24）。
- Produces: wasm の configure / build が GoogleTest を取り込まなくなる。ネイティブビルドは不変。

- [ ] **Step 1: `third_party/CMakeLists.txt` を変更する**

GoogleTest ブロック（L9-12）を `if(BUILD_TESTING)` で包む（2 つの `set()` 行もガード内へ移す — これらは gtest の設定であり、gtest が無ければ意味をなさない）:

```cmake
# GoogleTest (unit testing framework) — only when tests are built.
if(BUILD_TESTING)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    add_subdirectory(googletest)
endif()
```

- [ ] **Step 2: ネイティブテストが引き続きビルド・成功することを確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS — 18/18 テスト（BUILD_TESTING=ON → gtest は引き続き構成され、`test/` も引き続き追加される）。ガードがネイティブテストを disable していないことの確認（Review Focus 項目 2）。

- [ ] **Step 3: WASM ビルドが引き続き成功し、軽量化されることを確認する**

Run: `source $EMSDK/emsdk_env.sh && cmake --preset wasm && cmake --build --preset wasm-build --parallel && node wasm/test/reset.test.js`
Expected: configure ＋ build 成功。GoogleTest は wasm ビルドで構成されなくなる（BUILD_TESTING=OFF）。`reset.test.js` は引き続き `RESET_OK`。

- [ ] **Step 4: コミットする**

```bash
git add third_party/CMakeLists.txt
git commit -m "[update] Guard GoogleTest with BUILD_TESTING in third_party CMake."
```

---

### Task 3: CI に WASM ビルド＋Node テストジョブを追加する（R18-5）

**Files:**
- Modify: `.github/workflows/ci.yml`

**Interfaces:**
- Consumes: `wasm` / `wasm-build` preset。3 つの Node テストファイル。
- Produces: 毎 push / PR で WASM バインディングを configure ＋ build し Node テストを実行する CI ジョブ。wasm 回帰を自動検出する。

- [ ] **Step 1: `.github/workflows/ci.yml` にジョブを追加する**（`build-and-test` と並ぶ 2 つ目のジョブとして）:

```yaml
  wasm:
    name: wasm / node tests
    runs-on: ubuntu-latest
    container: emscripten/emsdk
    steps:
      - name: Checkout
        uses: actions/checkout@v6
        with:
          submodules: recursive
      - name: Configure
        run: cmake --preset wasm
      - name: Build
        run: cmake --build --preset wasm-build --parallel
      - name: Test
        run: |
          node wasm/test/harness.test.js
          node wasm/test/reset.test.js
          node wasm/test/step_result.test.js
```

`container: emscripten/emsdk` の根拠: Emscripten 公式イメージが emcc・cmake・node を提供し、`EMSDK=/emsdk` を設定するため、`wasm` preset の `$env{EMSDK}/upstream/...` ツールチェーンパスが解決される。ubuntu のみ（コンテナは linux）。os / config マトリクスは不要。

- [ ] **Step 2: ジョブのコマンドをローカルのコンテナで検証する**（Review Focus 項目 3 — CI 環境はリポジトリのテストではカバーできない）

Run: `docker run --rm -v "$PWD:/src" -w /src emscripten/emsdk bash -lc 'cmake --preset wasm && cmake --build --preset wasm-build --parallel && node wasm/test/harness.test.js && node wasm/test/reset.test.js && node wasm/test/step_result.test.js'`
Expected: コンテナ内で 3 つの Node テストすべてが成功。もしイメージが `node` を PATH に持たない、または `EMSDK` を別値に設定している場合は、ジョブを調整する（例: emsdk activate ステップや `ENV EMSDK=/emsdk` の追加）し、差異を ledger に記録する。注: これは ~1–2 GB のイメージを pull する。実行環境でそれが許容できない場合はローカル実行をスキップし、push 後の初回 CI 実行（ユーザーが push / merge）に頼り、その旨を deferred verification として ledger に記録する。

- [ ] **Step 3: コミットする**

```bash
git add .github/workflows/ci.yml
git commit -m "[add] Add a WASM build-and-test job to CI."
```

---

### Task 4: 非数値 duration 拒否をテストで pin する（R6 / minor #8）

**Files:**
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: `parse_experiment_config_json`（非数値の `duration` を `read_optional_number` で拒否、エラー `"field 'duration' must be a number"`、config.cpp L33-44）。
- Produces: 拒否挙動が黙って変わらないことを示す回帰 pin。

- [ ] **Step 1: `test/test_config.cpp` にテストを追加する**

`NullDurationMeansUnbounded`（L857）の近傍に追加する。これは GREEN 開始の pin である（挙動は既に存在し、R6 が「behavior unchanged by construction」と裁定）。よって RED フェーズはなく、その旨を明示する。

```cpp
TEST(ConfigJson, NonNumericDurationRejected) {
    const std::string json = R"({
        "simulator": { "dt": 0.05, "duration": "ten", "seed": 42 }
    })";
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(json, config, error));
    EXPECT_NE(error.find("duration"), std::string::npos);
    EXPECT_NE(error.find("must be a number"), std::string::npos);
}
```

（近傍の commit 済みテストと合わせ、`rsse::` 名前空間接頭辞を使う。例: L861-864。）

- [ ] **Step 2: ビルドして実行する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: 即 PASS（パーサは既に `"duration": "ten"` を拒否する）。もし FAIL したら、拒否挙動が変わったことを意味する — 進む前に調査すること（それは pin ではなく実的回帰）。

- [ ] **Step 3: コミットする**

```bash
git add test/test_config.cpp
git commit -m "[add] Pin non-numeric duration rejection in config parser tests."
```

---

### Task 5: README に `wasm_result` の O(n) コストを明記する（R16）

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: ADR Decision 2 と experiment_runner.hpp L159-164 に既に文書化済みの O(n) / 終端呼び出し semantics。
- Produces: README の WASM 節が、`wasm_result` が終端の O(n) コピーであり毎フレーム polling に不向きだと警告する。

- [ ] **Step 1: README の WASM 節に注記を追加する**

`wasm_result` の行は API テーブル（L60）にあり、結果オブジェクトの構造は L73 で説明されている。experiment_runner.hpp L162-164 を mirror する文を L73 の段落の後に追加する:

> `wasm_result` は蓄積された全データのコピーを返す（O(n)）ため、終端／メトリクス取得用の呼び出しであり、リアルタイムループでの毎フレーム呼び出しには適しません。リアルタイム描画には `wasm_reset` / `wasm_step` が返すフレームデータを使ってください。

（正確な配置: L73 の段落の後、または `wasm_result` のテーブルセルの拡張 — 実装者の選択。可読性のため段落を推奨。）

- [ ] **Step 2: ビルド／テストは不要（ドキュメントのみ）。** README が正しくレンダリングされることを確認する。

- [ ] **Step 3: コミットする**

```bash
git add README.md
git commit -m "[update] Document wasm_result O(n) cost in the README."
```