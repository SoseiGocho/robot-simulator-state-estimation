# 2D ロボットシミュレーター状態推定

2D 移動ロボットのシミュレーターと、その中で動作するデータ同化状態推定器を比較と評価するソフトウェアです。

## 概要

ロボットが直線と回転の制御入力から運動モデルに従って移動し、その軌跡を記録します。
記録した軌跡はヘッダ付き CSV（`time,x,y,theta`）で出力でき、Python ツールで可視化できます。

GPS 位置センサをシミュレートし、観測値を専用の CSV（`time,obs_x,obs_y`）に記録できます。
観測間隔・ノイズの種類（ガウス / 一様 / スパイク、組み合わせ可）・ノイズパラメータ・出力の有無は CLI と設定ファイルで制御します。

現状は C++ コア（シミュレーター、CLI）と軌跡の可視化用 Python ツールが実装済みです。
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
    "initial_state": {"x": 0.0, "y": 0.0, "theta": 0.0}
  },
  "output": {
    "format": "csv",
    "path": "output.csv"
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
    }
  }
}
```

未知のキーや型の違う値はエラーとして拒否されます（タイプミスを見逃さないため）。
`dt` と `duration` は正の値でなければなりません。
`types` は `gaussian`・`uniform`・`spike` のみ・重複なし・空不可で、`sigma` は `gaussian`、`range` は `uniform`、`spike_probability` と `spike_sigma` は `spike` が含まれるときのみ指定できます。

## プロットの利用

CSV で出力した軌跡を Python で可視化できます。詳細は [`script/README.md`](./script/README.md) を参照してください。

## 構造

| ディレクトリ | 内容 |
| --- | --- |
| `include/` | パブリックヘッダ（ライブラリと実行ファイルの双方が依存） |
| `library/` | `robot_simulator_state_estimation_lib`（コア実装） |
| `source/` | CLI 実行ファイル `robot_simulator_state_estimation`（`main.cpp`） |
| `test/` | テスト（Google Test）：`test_eigen_smoke`、`test_csv_writer`、`test_config`、`test_simulator`、`test_gps_sensor`、`test_noise_model`、`test_observation_schedule` |
| `script/` | 補助スクリプト（軌跡プロット、実験タスクランナー） |
| `third_party/` | Eigen3、nlohmann/json、GoogleTest（git submodule） |

## License

このリポジトリは [MIT License](./LICENSE) の下で公開されています。