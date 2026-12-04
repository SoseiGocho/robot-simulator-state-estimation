# プロット用Pythonツール

C++シミュレーターがCSVで出力する軌跡（trajectory）をプロットします。

## CSVの生成

シミュレーターを実行します（デフォルトはドキュメント済みのシナリオに一致します:
`v=1.0`、`w=0.2`、`dt=0.01`、`duration=10s`、原点スタート）:

```bash
./build/debug/source/robot_simulator_state_estimation --out csv --output output.csv
```

その他のオプション（全オプションは`--help`で確認できます）。例えば開始点を別にする場合:

```bash
./build/debug/source/robot_simulator_state_estimation --v 1.0 --w 0.2 --initial-x 1 --initial-y -1
```

## 軌跡のプロット

これは[`uv`](https://docs.astral.sh/uv/)スクリプトプロジェクトです。初回実行時にバーチャル環境が
作成・構築されます。

```bash
cd python
uv sync
uv run plot_trajectory.py output.csv -o trajectory.png
```

プロットは既定でカレントディレクトリの`trajectory.png`として保存されます。

## 出力について

プロットは2段の図になります。上段が平面内の軌跡（開始点を緑・終点を赤で表示）、
下段が各チャンネル（`x`、`y`、`theta`）の時間変化です。

> 注: 本環境では画像の読み込みができないため、出力プロットの視覚的検証は除外してください。
> コードが`trajectory.png`を生成することのみを確認してください。
