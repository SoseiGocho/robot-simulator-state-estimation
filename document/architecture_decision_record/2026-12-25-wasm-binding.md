# WebUI の WASM バインディング方式と境界 (2026-12-25)

- **Status:** Accepted

## Context

プロジェクトの次の方向性は、リアルタイムなインタラクティブ WebUI である。目標は、ブラウザ内でシミュレーターと状態推定器を動かし、真の軌跡・推定値・センサ観測をリアルタイムに可視化するとともに、実験の開始と終了を利用者がインタラクティブに操作できるようにすることである。

この決定に関わる力・制約・既存のコード:

- **リアルタイムのインタラクティブ性には、シミュレーションをブラウザ内で動かす必要がある。** シミュレーションをサーバー側で動かし、ブラウザがフレームごとに制御入力を送る構成では、往復遅延がリアルタイムな操作を不可能にする。したがってシミュレーション自体をブラウザ内で動かさなければならない。
- **単一の実装源（single source of truth）が必要である。** CLI・テスト・ブラウザは同じ C++ コア実装を共有すべきだ。シミュレーターと推定器を JavaScript や Python で再実装すると、二つの実装間の乖離と保守負担が生じる。
- **下流のスタックは Python である。** データ蓄積（SQLite）、統計分析、DNN による非線形モデル近似はすべて Python で行う。WebUI はインタラクションと可視化に専念し、蓄積・分析は Python に任せる。
- **既存の C++ コアにはインタラクティブ API が既に存在する。** `ExperimentRunner` は `reset(config)` / `step(control)` / `result()` を提供する（ADR 2026-12-24-step-reset-api）。その ADR の Decision 5 は「wall-clock 同期は呼び出し側の責務、`step()` は常に正確に 1 `dt` 進める」とし、既に WebUI での利用を想定している。
- **静的ホスティングが望ましい。** フロントエンドが静的ページであれば、サーバー側の描画インフラなしでホストできる。

検討して否決した代替案: **Python バインディング・バックエンド**（C++ コアを pybind11 で公開し、FastAPI サーバーから配信し、ブラウザがそのサーバーと通信する）。否決の理由は、リアルタイムのインタラクティブ性にはシミュレーションをブラウザ内に置く必要があり、フレームごとのネットワーク往復がそれを壊すこと、および単一の実装源を壊すこと（ブラウザ側に C++ コアとは別の JS 側描画ロジックが必要になる）である。

関連する既存決定: rng-streams（RNG の所有とシード決定性）、encoder-odometry（ZOH 融合経路）、step-reset-api（インタラクティブ API — 本 ADR の Decision 7 がその Decision 2 を改修する）。

## Decision

1. **WebUI アーキテクチャ: C++ コア → WASM（embind）→ ブラウザ・フロントエンド。** C++ コアを Emscripten で WebAssembly にコンパイルし、embind で C++ と JavaScript をバインドする。シミュレーションはブラウザ内で動く。Python はデータ蓄積（SQLite）、統計分析、DNN によるモデル近似にのみ使う。

2. **バインディングの境界は `reset` / `step` / `result` の三つである。**
   - `reset(config)` は実験を開始し、t=0 のフレームを返す。
   - `step(control)` は 1 `dt` 進めてそのフレームを返す。bounded な実行では終端到達時に「終了」（`std::nullopt`）を返す。
   - `result()` はデータのエクスポートとメトリクス取得のための終端呼び出しである。O(n) のコピーなので、毎フレームでは呼ばない。
   - wall-clock 同期は JS 側の責務とする（WebUI が実経過時間を蓄積し、`dt` に達した時点で `step()` を呼ぶ）。これは step/reset ADR の Decision 5 を踏襲し、C++ 側を fixed-time stepping のまま保って決定性を維持するためである。

3. **config は JSON 文字列として境界を越える。** バインディングは JSON 文字列を受け取り、既存の `parse_experiment_config_json()` でパースする。これによりスキーマ・検証・未知キー拒否を丸ごと再利用し、`ExperimentConfig` 構造体そのものを embind でバインドする手間を回避する。

4. **StepFrame は JS 側のミラーとして境界を越える。** `StepFrame` は Eigen 型（`State` = Vector3d、`covariance` = Matrix3d、`Observation` = Vector2d）と `std::optional` を含むが、これらは embind の境界を直接越えられない。そのため JS 側に対応する素のデータ形状を定義し、バインディング層で変換する: ベクトルは配列へ、covariance は平坦なスカラー列（またはネストされた 3×3）へ、optional は null／値へ。具体的な表現（平坦かネストか、null か undefined か、フィールド命名）は実装計画で決める。

5. **ExperimentRunner の所有は関数型・単一インスタンスとする。** フリー関数（`wasm_reset` / `wasm_step` / `wasm_result`）を、静的な runner インスタンス 1 つが裏付ける。WebUI は実験を 1 つずつ動かすため、これにより JS 側のハンドル管理が不要になり、`ExperimentConfig` を取るコンストラクタをバインドする難しさも回避できる。将来並行実験が必要になれば、その時点で `class_<ExperimentRunner>` バインディングに切り替える。

6. **例外は有効化する。** `reset()` / `step()` が投げる C++ 例外（step/reset ADR の Decision 7 に従う）を `-fexceptions` 経由で JavaScript へ伝播させ、WebUI が config 検証エラーを捕捉して利用者に表示できるようにする。

7. **ADR 2026-12-24-step-reset-api の Decision 2 を改修する: JSON で unbounded duration を表現可能にする。** WebUI の目標はリアルタイム・インタラクティブなことであり、unbounded な実行（duration = `nullopt`、無限にフレームを供給し、開始と終了を JS 側が制御する）が不可欠である。そのため JSON スキーマは `"duration": null` → `nullopt` によって unbounded を表現可能にする。これは step/reset ADR の Decision 2（「unbounded duration は JSON/CLI で表現しない」）を改修するものである。CLI 側のバッチ制約は `run()` が既に担保している（`nullopt` を `std::invalid_argument` で拒否する）ため、新しいスキーマ制約は不要であり、パーサー（`parse_experiment_config_json`）を null→`nullopt` を受理するよう変更することのみで足りる。

## Consequences

利点:

- シミュレーションをブラウザ内で動かすことで、リアルタイムなインタラクティブ性を実現する（ネットワーク往復なし）。
- 単一の実装源: CLI・テスト・ブラウザが C++ コアを共有する。
- 静的ホスティングが可能になる。
- config の検証を再利用するため、バインディングの表面は小さい（reset/step/result ＋ JSON config）。
- unbounded な実行を JSON で表現でき、WebUI のインタラクティブな開始・終了操作が可能になる。
- 関数型・単一インスタンス API は JS にとって最も単純である（ハンドル管理が不要）。

コスト／トレードオフ:

- Emscripten ツールチェーンが必須になり、ビルドの複雑さが増す。WASM ビルドはネイティブの CMake preset とは別の経路になる（あるいはどう統合するかは実装計画で決める）。
- StepFrame のミラーには変換ロジックと表現の決定（平坦かネストか、null か undefined か）が要る。
- 関数型・単一インスタンス API は実験を 1 つしか同時に扱えない（WebUI には十分で、並行化には class_ バインディングへのリファクタリングが要る）。
- unbounded の改修は既存 ADR の Decision 2 を変更するため、ADR の更新を伴う。パーサーの変更（null→`nullopt`）は config スキーマに影響する。CLI 側は `run()` の拒否に依存するため、検証段により分かりやすいエラーメッセージを足すと良いかもしれない（任意の磨き込み）。
- 例外の有効化はコードサイズを増やす。

置き換える既存決定: ADR 2026-12-24-step-reset-api.md の Decision 2 を改修する（unbounded duration が JSON で表現可能になる。CLI 側の bounded 制約は `run()` が引き続き担保する）。