# プロット用 Python ツール

C++ シミュレーターが CSV で出力する軌跡をプロットします。

## CSV の生成

プロット対象の軌跡 CSV は C++ シミュレーターで生成します。実行コマンドとオプションの詳細はルート `README.md` の「CLI の利用」を参照してください。以下はリポジトリルートでの実行例（既定値）です。

```bash
./build/debug/source/robot_simulator_state_estimation --out csv --output output.csv
```

## 軌跡のプロット

これは [`uv`](https://docs.astral.sh/uv/) スクリプトプロジェクトです。初回実行時にバーチャル環境が作成されます。

以下のコマンドはリポジトリルートで実行します。`cd python` で移動後、リポジトリルートにある CSV を `../output.csv` として指定します。

```bash
cd python
uv sync
uv run plot_trajectory.py ../output.csv -o trajectory.png
```

プロットは既定でカレントディレクトリの `trajectory.png` として保存されます。

## プロットの内容

プロットは 2 段の図で構成されています。上段が平面内の軌跡（開始点は緑、終点は赤）、下段が各チャンネル（`x`、`y`、`theta`）の時間変化です。