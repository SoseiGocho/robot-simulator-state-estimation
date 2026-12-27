# ExperimentRunner のインタラクティブ step()/reset() API (2026-12-24)

- **Status:** Accepted

## Context

`ExperimentRunner` は `run()` 一本のバッチ指向だった: config を与えて一括で完走させ、結果を受け取る。対話的な利用——一歩ずつ進める、途中の状態を取り出す、別の config で実験をやり直す——には、段階的に進行する API が必要になる。

関わる力・制約:

- `run()` の出力は変えない（既存テストと CLI が依存）。
- header-only・単一スレッド前提。
- 決定性: fixed-time stepping、RNG は config のシードから生成。
- CLI 経路は `validate_experiment_config` が検証済みだが、プログラマチック経路（reset/step）には同等の検証がなかった。

関連する既存決定: rng-streams（RNG の所有とシード決定性）、encoder-odometry（ZOH 融合経路）、kalman-filter-unification。

実装計画（「どう」を記録）: `document/plan/2026-12-23-step-reset-api.md`。本 ADR は「なぜ」を記録する。

## Decision

1. **エントリポイント分離**: `run()` はバッチ・固定 control のまま残す。`initialize(config)` / `advance(control)` を切り出し、`run()` / `reset()` / `step()` で共有する（ループ論理の二重化を構造的に防止）。
2. **`duration` のオプショナル化**: `SimulationConfig::duration` を `std::optional<double>`（既定 10.0）にする。`nullopt` は無制限（unbounded）を意味する。**JSON/CLI では unbounded duration を表現しない** — JSON での指定不在は従来どおり既定 10.0（後方互換）。unbounded はプログラマチックな設定のみで表す。（→ 2026-12-25 改修: JSON の `"duration": null` で unbounded を表現可能にした。CLI 側の bounded 制約は `run()` が担保。詳細は ADR 2026-12-25-wasm-binding の Decision 7。）
3. **StepFrame**: `reset()` は t=0 の `StepFrame` を返し、`step(control)` は各歩のフレームを返す。`estimate` / `covariance` は推定器が有効な時のみ存在し、GPS / エンコーダ観測はオプショナル。
4. **step() の終端セマンティクス**: bounded は終端到達で `std::nullopt`、unbounded は無限にフレームを供給、`reset()` 前の呼び出しは `std::logic_error`。
5. **wall-clock 同期は呼び出し側責務**: `step()` は常に正確に 1 `dt` 進める（fixed-time stepping が C++ 側の決定性を保つ）。
6. **`result()` はコピーを返す**: 終端・メトリクス取得用であり、毎フレームの polling 用ではない（O(n) コピー）。
7. **例外は run()/reset()/step() から表面化**: 部品ファクトリが自然に投げる。コンストラクタからは投げない。
8. **`dt <= 0` は拒否**: `initialize()` 冒頭で `std::invalid_argument` を投げる（すべてのエントリポイントをカバー）。

## Consequences

利点:

- バッチ `run()` の互換を保ちつつ、対話 API（reset/step/result）が追加される。
- 単一実装源（initialize/advance）により run()/reset()/step() 経路の乖離が構造的に防がれ、等価性テストがそれを証明する。
- 決定性が維持される（同一 config → 同一実験。reset で RNG 再シード）。

コスト／トレードオフ:

- `result()` は O(n) コピー — 毎フレーム呼ぶと O(n²) に悪化する。doc に注記した。
- unbounded duration は JSON/CLI で表現できない（意図的。必要になれば後方互換を壊す別決定として扱う）。→ 2026-12-25: その別決定が ADR 2026-12-25-wasm-binding の Decision 7 として採られ、JSON は `"duration": null` で unbounded を表現可能になった。
- 例外の位置がコンストラクタから run()/reset()/step() へ移った。
- `run()`/`reset()` の `dt <= 0` 挙動が未定義動作から `std::invalid_argument` に変化する（意図的。有効な config の出力は不変）。
- `run()` 後の `step()`（bounded は即 nullopt）は計画に明記されない創発的挙動（一貫しており低リスク）。

置き換える既存決定: なし（後方互換の追加）。