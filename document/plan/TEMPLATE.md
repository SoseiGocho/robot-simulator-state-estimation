# <機能名> 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** <この計画で作るものを1文で>

**Architecture:** <アプローチを2〜3文で>

**Tech Stack:** <主要な技術/ライブラリ。例: C++20, CMake, Eigen3, nlohmann/json, GoogleTest>

**Spec:** <この計画が実装する仕様・設計文書へのパス。無い場合は「なし」と書き、その旨を実行時の ledger に残す（spec 無しの判断は暫定扱い）>

## Global Constraints

<仕様全体の要件を1行ずつ、仕様からそのままコピーした正確な値で記載する。全タスクの要件は暗黙にこの節を含む。>

<!-- 本プロジェクトの例（必要に応じて追記）:
- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）
-->

## Review Focus

<仕様は示唆するが、どのタスクのテストにもカバーされない入力クラス・失敗モードのうち、ソフトウェアを使う人にとって最も噛みつきやすいものを1行ずつ。各行に対し、所有するタスクにそのテストを追加する。該当なしなら「なし」と明記する（未確認ではなく確認済み）。>

---

### Task 1: <コンポーネント名>

**Files:**
- Create: `library/<file>.cpp`
- Modify: `include/robot_simulator_state_estimation/<header>.hpp`
- Test: `test/test_<name>.cpp`

**Interfaces:**
- Consumes: <先行タスクから使うもの — 正確なシグネチャ>
- Produces: <後続タスクが依存するもの — 正確な関数名・引数/戻り値の型>

- [ ] **Step 1: 失敗するテストを書く**

```cpp
TEST(<Suite>, <Behavior>) {
    // 仕様からの正確な値でアサートする
    EXPECT_EQ(<actual>, <expected>);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target <test_name> && ctest --preset debug -R <test_name>`
Expected: <FAIL の理由。C++ では未実装シンボルを参照するため「コンパイルエラー」も valid な RED>

- [ ] **Step 3: `<exact/path>` に `<シグネチャ>` を実装する**

<シグネチャとテストから決まらない場合のみ1行で方針を書く。署名・テストで決まる本体は書かない。アルゴリズムのみコードブロックを添える。>

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target <test_name> && ctest --preset debug -R <test_name>`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add test/<test_name>.cpp library/<file>.cpp
# 接頭辞はリポジトリ慣習に合わせる: [add] / [fix] / [update] / [remove]（説明の末尾にピリオド）
git commit -m "[add] <具体的な機能>."
```

### Task 2: <次のコンポーネント名>

<!--
タスクの切り方:
- 「単独でテスト可能」かつ「単独でレビューが却下されうる」最小単位。
- セットアップ/設定/スキャフォールドは、その成果物が必要なタスクに吸収する。
- 隣り合うタスクを「片方は承認・片方は却下」できるなら分ける。

新規テスト実行ファイルを作る場合の追記（必須）:
- `test/CMakeLists.txt` に `add_executable` / `target_link_libraries` / `add_test` を追加
- `test/.gitignore` に `!/test_<name>.cpp` を追記（ホワイトリスト方式のため）
-->
