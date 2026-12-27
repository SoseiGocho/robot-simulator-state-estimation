# 2D ロボットシミュレーター状態推定

2D 移動ロボットのシミュレーターと、その中で動作するデータ同化状態推定器を比較と評価するソフトウェアです。

## 概要

ロボットが直線と回転の制御入力から運動モデルに従って移動し、その軌跡を記録します。
記録した軌跡はヘッダ付き CSV（`time,x,y,theta`）で出力でき、Python ツールで可視化できます。

GPS 位置センサをシミュレートし、観測値を専用の CSV（`time,obs_x,obs_y`）に記録できます。
観測間隔・ノイズの種類（ガウス / 一様 / スパイク、組み合わせ可）・ノイズパラメータ・出力の有無は CLI と設定ファイルで制御します。

ホイールエンコーダセンサをシミュレートし、観測値（量子化されたホイールティック増分）を専用の CSV（`time,delta_counts_left,delta_counts_right`）に記録できます。状態推定器とエンコーダの両方が有効なときは、ホイールオドメトリが推定器の予測に融合されます。

プロセスノイズを有効にすると真の軌跡に摂動を与えられます。状態推定器（EKF / KF）はシミュレーションと並行して動作し、GPS 観測からロボットの状態を推定します。
推定器が有効なときは推定誤差指標（位置誤差 `distance`・方位誤差 `theta_error`）も計算され、CSV に出力できます。

現状は C++ コア（シミュレーター、CLI、状態推定器、プロセスノイズ、推定誤差指標、ホイールエンコーダセンサとオドメトリ融合）と軌跡の可視化用 Python ツールが実装済みです。
さらに、C++ コアをブラウザから WASM として利用するためのバインディング層（Emscripten / embind）も実装しており、リアルタイム描画 WebUI の下地となります（WebUI 本体は未実装）。
以降の目標は、Python インターフェース、リアルタイム描画 WebUI、DNN による非線形モデル近似、SQLite による実験データの蓄積と統計分析です（いずれも未実装）。

## ビルドとテスト

CMake 3.21 が必要です。必ず preset を使い、`CMAKE_BUILD_TYPE` を手動で指定しないでください。

新規クローン時は、先に `git submodule update --init --recursive` を実行してください。

```bash
cmake --preset debug
cmake --build --preset debug --parallel
ctest --preset debug
```

Release は `debug` を `release` に読み替えてください。

- ビルド出力先は preset ごとに固定（`build/debug`、`build/release`。ルート直下の `build/` ではない）
- テストは `BUILD_TESTING=ON` でのみ構成される（preset が自動で有効化）

## WASM バインディング

C++ コア（`ExperimentRunner`）をブラウザから WASM として利用するための embind バインディング層です。リアルタイム描画 WebUI の基盤となります（WebUI 本体は未実装）。

ビルドには Emscripten（emsdk）と `EMSDK` 環境変数が必要です。`wasm` preset はネイティブの `debug` / `release` とは別に、`toolchainFile` で Emscripten ツールチェーンを指定します。

```bash
cmake --preset wasm
cmake --build --preset wasm-build
```

ビルド出力は `build/wasm/binding.js` と `build/wasm/binding.wasm` です。`MODULARIZE` により、JavaScript 側は `createModule()` ファクトリからモジュールを受け取ります。

テストには Node.js が必要です。`node wasm/test/harness.test.js` でハーネスを、`node wasm/test/reset.test.js` / `node wasm/test/step_result.test.js` でバインディングを検証します。`ctest` はネイティブの GoogleTest 用であり、WASM の Node テストは含まれません。

公開 API は三つの関数と `StepFrameView` 構造体です（境界の詳細は ADR 2026-12-25-wasm-binding）。

| 関数 | 引数 | 戻り値 | 説明 |
| --- | --- | --- | --- |
| `wasm_reset` | 設定 JSON 文字列 | `StepFrameView` | シミュレーターを初期化し t=0 のフレームを返します。不正な設定のときは例外を投げます（JS 側から `try` / `catch` で捕捉でき、エラーメッセージは保持されます）。 |
| `wasm_step` | 直線速度 `v`、角速度 `omega` | `StepFrameView` または `null` | 制御入力で 1 ステップ進め、フレームを返します。bounded 実行の終端に達すると `null` を返します。`wasm_reset` の前に呼ぶと `std::logic_error` が投げられます。 |
| `wasm_result` | なし | 結果オブジェクト | 蓄積された軌跡・観測・推定値・エンコーダ観測・警告を返します。 |

`StepFrameView` のフィールド:

| フィールド | 型 | 意味 |
| --- | --- | --- |
| `time` | `number` | 時刻 [s] |
| `trueState` | `number[]` | 真の状態 `[x, y, theta]` |
| `estimate` | `number[]` または `null` | 推定状態 `[x, y, theta]`（推定器無効時は `null`） |
| `covariance` | `number[]` または `null` | 推定誤差共分散（行優先の平坦 9 要素。推定器無効時は `null`） |
| `gpsObs` | `number[]` または `null` | GPS 観測 `[x, y]`（GPS 無効時は `null`） |
| `encoderTicks` | `number[]` または `null` | エンコーダ観測（ホイールティック増分。エンコーダ無効時は `null`） |

`wasm_result` が返すオブジェクトは `trajectory` / `observations` / `estimates` / `encoderObservations` / `warnings` を持ちます。各サンプルは `{ time, … }` の形で（CSV の列に対応）、`warnings` は文字列配列です。

`wasm_result` は蓄積された全データのコピーを返す（O(n)）ため、終端／メトリクス取得用の呼び出しであり、リアルタイムループでの毎フレーム呼び出しには適しません。リアルタイム描画には `wasm_reset` / `wasm_step` が返すフレームデータを使ってください。

使い方の例:

```js
const createModule = require("./build/wasm/binding.js");
createModule().then((Module) => {
    Module.wasm_reset(JSON.stringify({ simulator: { dt: 0.1, duration: 10.0 } }));
    let frame = Module.wasm_step(1.0, 0.0);
    while (frame !== null) {
        console.log(frame.time, frame.trueState);
        frame = Module.wasm_step(1.0, 0.0);
    }
    const result = Module.wasm_result();
});
```

## CLI の利用

ビルド後の実行ファイル（`build/debug/source/robot_simulator_state_estimation`）でシミュレーションを実行し、CSV を出力できます。

```bash
./build/debug/source/robot_simulator_state_estimation --out csv --output output.csv
```

主なオプションは以下のとおりです。

| オプション | 意味 | 既定値 |
| --- | --- | --- |
| `--config` | 設定 JSON ファイルのパス | なし |
| `--v` | 直線速度 [m/s] | `1.0` |
| `--w` | 角速度 [rad/s] | `0.2` |
| `--dt` | 時間刻み [s] | `0.01` |
| `--duration` | シミュレーション時間 [s] | `10` |
| `--seed` | 乱数シード | `42` |
| `--initial-x` | 初期位置 x [m] | `0` |
| `--initial-y` | 初期位置 y [m] | `0` |
| `--initial-theta` | 初期向き [rad] | `0` |
| `--out` | 出力形式 (`csv` / `none`) | `csv` |
| `--output` | 出力 CSV パス | `output.csv` |
| `--process-noise` | 真の軌跡へのプロセスノイズ付加 (`on` / `off`) | `off` |
| `--process-noise-sigma-x` | プロセスノイズの x 成分スペクトル密度 [m/sqrt(s)] | `0.1` |
| `--process-noise-sigma-y` | プロセスノイズの y 成分スペクトル密度 [m/sqrt(s)] | `0.1` |
| `--process-noise-sigma-theta` | プロセスノイズの theta 成分スペクトル密度 [rad/sqrt(s)] | `0.1` |
| `--gps` | GPS センサ (`on` / `off`) | `on` |
| `--gps-period` | GPS 観測間隔 [s] | `0.1` |
| `--gps-noise` | ノイズ付加 (`on` / `off`) | `on` |
| `--gps-noise-type` | ノイズの種類（`gaussian` / `uniform` / `spike`、`+` 区切りで複数指定可） | `gaussian` |
| `--gps-noise-sigma` | ガウスノイズの標準偏差 [m] | `0.1` |
| `--gps-noise-range` | 一様ノイズの半幅 [m] | `0.2` |
| `--gps-noise-spike-probability` | スパイクノイズの発生確率（軸ごと） | `0.05` |
| `--gps-noise-spike-sigma` | スパイクノイズの標準偏差 [m] | `1.0` |
| `--gps-out` | GPS 観測の出力形式 (`csv` / `none`) | `csv` |
| `--gps-output` | GPS 観測 CSV のパス | `gps.csv` |
| `--robot-wheel-radius` | 車輪半径 [m] | `0.05` |
| `--robot-track-width` | トレッド幅（車輪間距離）[m] | `0.30` |
| `--robot-counts-per-revolution` | エンコーダ分解能 [counts/rev] | `500` |
| `--encoders` | ホイールエンコーダセンサ (`on` / `off`) | `on` |
| `--encoders-period` | エンコーダ観測間隔 [s] | `0.02` |
| `--encoders-out` | エンコーダ観測の出力形式 (`csv` / `none`) | `csv` |
| `--encoders-output` | エンコーダ観測 CSV のパス | `encoders.csv` |
| `--estimator` | 状態推定器の実行 (`on` / `off`) | `off` |
| `--estimator-type` | 推定器の種類 (`ekf` / `kf`) | `ekf` |
| `--estimator-q-x` | 推定器プロセスノイズの x 成分スペクトル密度 [m/sqrt(s)] | `0.1` |
| `--estimator-q-y` | 推定器プロセスノイズの y 成分スペクトル密度 [m/sqrt(s)] | `0.1` |
| `--estimator-q-theta` | 推定器プロセスノイズの theta 成分スペクトル密度 [rad/sqrt(s)] | `0.1` |
| `--estimator-r-x` | 観測ノイズの標準偏差 x [m] | GPS ノイズ共分散から導出 |
| `--estimator-r-y` | 観測ノイズの標準偏差 y [m] | GPS ノイズ共分散から導出 |
| `--estimator-p0-x` | 初期推定誤差の標準偏差 x [m] | `1.0` |
| `--estimator-p0-y` | 初期推定誤差の標準偏差 y [m] | `1.0` |
| `--estimator-p0-theta` | 初期推定誤差の標準偏差 theta [rad] | `0.5` |
| `--estimator-out` | 推定値の出力形式 (`csv` / `none`) | `csv` |
| `--estimator-output` | 推定値 CSV のパス | `estimate.csv` |
| `--metrics-out` | 推定誤差指標の出力形式 (`csv` / `none`) | `csv` |
| `--metrics-output` | 指標 CSV のパス | `metrics.csv` |
| `--simulator-integrator` | 真の軌跡の積分手法 (`euler` / `rk4` / `exact`) | `exact` |
| `--estimator-integrator` | 推定器の積分手法 (`euler` / `rk4` / `exact`) | `rk4` |

全オプションは `--help` で確認できます。

## 設定ファイル

実験パラメータは JSON ファイルでまとめて指定できます。`--config` で読み込み、コマンドラインオプションは設定ファイルの値を上書きします。

```bash
./build/debug/source/robot_simulator_state_estimation --config experiment.json --v 0.5
```

スキーマは以下のとおりです（すべてのフィールドは省略可。既定値は「CLI の利用」の表と同じ）。

```json
{
  "simulator": {
    "v": 1.0,
    "w": 0.2,
    "dt": 0.01,
    "duration": 10.0,
    "seed": 42,
    "integrator": "exact",
    "initial_state": {"x": 0.0, "y": 0.0, "theta": 0.0}
  },
  "output": {
    "format": "csv",
    "path": "output.csv"
  },
  "metrics": {
    "format": "csv",
    "path": "metrics.csv"
  },
  "process_noise": {
    "enabled": false,
    "sigma_x": 0.1,
    "sigma_y": 0.1,
    "sigma_theta": 0.1
  },
  "robot": {
    "wheel_radius": 0.05,
    "track_width": 0.30,
    "counts_per_revolution": 500
  },
  "sensors": {
    "gps": {
      "enabled": true,
      "period": 0.1,
      "noise": {
        "enabled": true,
        "types": ["gaussian"],
        "sigma": 0.1,
        "range": 0.2,
        "spike_probability": 0.05,
        "spike_sigma": 1.0
      },
      "output": {
        "format": "csv",
        "path": "gps.csv"
      }
    },
    "encoders": {
      "enabled": true,
      "period": 0.02,
      "output": {
        "format": "csv",
        "path": "encoders.csv"
      }
    }
  },
  "estimator": {
    "enabled": false,
    "type": "ekf",
    "integrator": "rk4",
    "q_x": 0.1,
    "q_y": 0.1,
    "q_theta": 0.1,
    "r_x": 0.1,
    "r_y": 0.1,
    "p0_x": 1.0,
    "p0_y": 1.0,
    "p0_theta": 0.5,
    "output": {
      "format": "csv",
      "path": "estimate.csv"
    }
  }
}
```

未知のキーや型の違う値はエラーとして拒否されます（タイプミスを見逃さないため）。
`dt` と `duration` は正の値でなければなりません。
`types` は `gaussian`・`uniform`・`spike` のみ・重複なし・空不可で、`sigma` は `gaussian`、`range` は `uniform`、`spike_probability` と `spike_sigma` は `spike` が含まれるときのみ指定できます。
`simulator.integrator` と `estimator.integrator` は `euler`・`rk4`・`exact` のみ指定できます。`estimator.type` が `kf` のとき `estimator.integrator` は `exact` にできません（exact 積分は theta = 0 における線形化を持たないため）。
`estimator.r_x` / `r_y` は省略可能です。未設定のとき、観測ノイズ共分散 R は GPS ノイズモデルから導かれます（GPS ノイズ無効時はゼロ行列）。片方のみ設定した場合も同様に R は GPS ノイズ共分散へフォールバックします（警告が出ます）。
`robot` の各パラメータと `sensors.encoders.period` は正の値でなければなりません。
状態推定器とエンコーダの両方が有効なとき、予測共分散 Q はエンコーダ量子化由来の制御ノイズ項（G・Σ_u・Gᵀ）が追加されます。Σ_u はロボットパラメータ・エンコーダ観測間隔・`dt` から導かれ、設定ファイルでは指定できません。

## プロットの利用

CSV で出力した軌跡を Python で可視化できます。詳細は [`script/README.md`](./script/README.md) を参照してください。

実験のバッチ実行には実験タスクランナー（`script/run_experiment.py`）を使えます。こちらも [`script/README.md`](./script/README.md) を参照してください。

## 構造

| ディレクトリ | 内容 |
| --- | --- |
| `include/` | パブリックヘッダ（ライブラリと実行ファイルの双方が依存） |
| `library/` | `robot_simulator_state_estimation_lib`（コア実装） |
| `source/` | CLI 実行ファイル `robot_simulator_state_estimation`（`main.cpp`） |
| `test/` | テスト（Google Test） |
| `script/` | 補助スクリプト（軌跡プロット、実験タスクランナー） |
| `third_party/` | Eigen3、nlohmann/json、GoogleTest（git submodule） |
| `wasm/` | WASM バインディング（Emscripten / embind。`binding.cpp` と Node テスト） |

## License

このリポジトリは [MIT License](./LICENSE) の下で公開されています。