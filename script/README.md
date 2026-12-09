# 補助スクリプト

C++ シミュレーターの出力を処理する Python スクリプト集です。

これは [`uv`](https://docs.astral.sh/uv/) スクリプトプロジェクトです。初回実行時にバーチャル環境が作成されます。

## 実験タスクランナー

シミュレーションを実行し、成果物をタイムスタンプ付きディレクトリに整理します。

```bash
cd script
uv sync
uv run run_experiment.py --duration 20 --seed 7
```

実行すると `runs/20251209_143022/` のようなディレクトリが作成され、以下が保存されます。

| ファイル | 内容 |
| --- | --- |
| `output.csv` | 軌跡（シミュレーターの標準出力） |
| `gps.csv` | GPS 観測値 |
| `config.json` | 有効な設定（既定値 ← ベース設定 ← CLI 上書きのマージ結果。常に保存） |
| `run.log` | 実行コマンドと stdout / stderr |

主なオプションは以下のとおりです。C++ CLI と同じ意味のオプションを受け取ります。

| オプション | 意味 |
| --- | --- |
| `--config` | 設定 JSON ファイルのパス |
| `--v` | 直線速度 [m/s] |
| `--w` | 角速度 [rad/s] |
| `--dt` | 時間刻み [s] |
| `--duration` | シミュレーション時間 [s] |
| `--seed` | 乱数シード |
| `--initial-x` / `--initial-y` / `--initial-theta` | 初期状態 |
| `--gps-period` | GPS 観測間隔 [s] |
| `--gps-noise-type` | ノイズの種類（`gaussian`、`uniform`、`+` 区切り） |
| `--gps-noise-sigma` | ガウスノイズの標準偏差 [m] |
| `--gps-noise-range` | 一様ノイズの半幅 [m] |
| `--runs-dir` | 実行結果の保存先ディレクトリ（既定: `runs`） |

## 軌跡のプロット

C++ シミュレーターが CSV で出力した軌跡をプロットします。

```bash
cd script
uv sync
uv run plot_trajectory.py ../output.csv -o trajectory.png
```

プロットは既定でカレントディレクトリの `trajectory.png` として保存されます。

### プロットの内容

プロットは 2 段の図で構成されています。上段が平面内の軌跡（開始点は緑、終点は赤）、下段が各チャンネル（`x`、`y`、`theta`）の時間変化です。