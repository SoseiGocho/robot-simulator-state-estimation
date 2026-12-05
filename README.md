# 2Dロボットシミュレーター状態推定

2D移動ロボットのシミュレーターと、その中で動作するデータ同化状態推定器を比較・評価するソフトウェア。

現状はC++コアのスケルトンです。以降の目標（未実装）：Pythonインターフェース、リアルタイム描画WebUI、
DNNによる非線形モデル近似、SQLiteによる実験データの蓄積・統計分析。

## 概要

ロボットが直線・回転の制御入力から運動モデルに従って移動し、その軌跡を記録します。
記録した軌跡はヘッダ付きCSV（`time,x,y,theta`）で出力でき、Pythonツールで可視化できます。

## ビルド & テスト

CMake 3.21 必須。必ずPresetを使い、`CMAKE_BUILD_TYPE`を手動で指定しないでください。

```bash
cmake --preset debug
cmake --build --preset debug --parallel
ctest --preset debug
```

Release は `debug` を `release` に読み替える。

- ビルド出力先は preset ごとに固定：`build/debug`、`build/release`（ルート直下の `build/` ではない）。
- テストは `BUILD_TESTING=ON` でのみ構成される（preset が自動で有効化）。

## CLI の利用

ビルド後の実行ファイル（`build/debug/source/robot_simulator_state_estimation`）でシミュレーションを実行し、
CSVを出力できます。

```bash
./build/debug/source/robot_simulator_state_estimation --out csv --output output.csv
```

主なオプション:

| オプション | 意味 | 既定値 |
| --- | --- | --- |
| `--config` | 設定JSONファイルのパス | なし |
| `--v` | 直線速度 [m/s] | `1.0` |
| `--w` | 角速度 [rad/s] | `0.2` |
| `--dt` | 時間刻み [s] | `0.01` |
| `--duration` | シミュレーション時間 [s] | `10` |
| `--seed` | 乱数シード | `42` |
| `--initial-x` | 初期位置 x [m] | `0` |
| `--initial-y` | 初期位置 y [m] | `0` |
| `--initial-theta` | 初期向き [rad] | `0` |
| `--out` | 出力形式 (`csv` / `none`) | `csv` |
| `--output` | 出力CSVパス | `output.csv` |

全オプションは `--help` で確認できます。

## 設定ファイル

実験パラメータはJSONファイルでまとめて指定できます。`--config` で読み込み、
コマンドラインオプションは設定ファイルの値を上書きします。

```bash
./build/debug/source/robot_simulator_state_estimation --config experiment.json --v 0.5
```

スキーマ（すべてのフィールドは省略可。既定値は下表のCLI既定値と同じ）:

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
  }
}
```

未知のキーや型の違う値はエラーとして拒否されます（タイプミスを見逃さないため）。
`dt` と `duration` は正の値でなければなりません。

## プロットの利用

CSVで出力した軌跡をPythonで可視化できます。詳細は [`python/README.md`](./python/README.md) を参照。

```bash
cd python
uv sync
uv run plot_trajectory.py output.csv -o trajectory.png
```

## 構造

| ディレクトリ | 内容 |
| --- | --- |
| `include/` | パブリックヘッダ（ライブラリ・実行ファイル双方が依存） |
| `library/` | `robot_simulator_state_estimation_lib`（コア実装） |
| `source/` | CLI実行ファイル `robot_simulator_state_estimation`（`main.cpp`） |
| `test/` | スモークテスト（`test_eigen_smoke`、`test_csv_writer`、`test_config`） |
| `python/` | 軌跡のプロット用Pythonツール |
| `third_party/` | Eigen3、nlohmann/json（git submodule） |

## License

このリポジトリは[MIT License](./LICENSE)の下で公開されています。
