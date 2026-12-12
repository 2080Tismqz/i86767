# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

i86767 は Verilog で記述した x87 系の浮動小数点コプロセッサです。80 ビットのスタックレジスタを 8 本備えています。ソフト CPU に直接接続するほか、別の FPGA に実装して SPI 経由でも使えます。

## シミュレーション

Debian または Ubuntu では、Icarus Verilog でテストを実行できます。実機は不要です。

    sudo apt install python3 iverilog
    python3 test.py

演算テストに加え、アドレス幅 20、24、32 ビットの各設定で SPI をテストします。Windows では Vivado XSim も使えます。

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux での SPI 使用例

[double.py](examples/double.py) は 21 を読み込み、`FADD ST(0), ST(0)` で 2 倍にしてメモリに書き戻します。正常に動作すると `42` と表示されます。

`i86767_spi` をホストに接続し、実行ユーザーに `/dev/spidev0.0` の読み書き権限があることを確認します。FPGA をリセットしてから次のコマンドを実行してください。

    sudo apt install python3-spidev
    python3 examples/double.py

## 組み込み方

`rtl/` 内の Verilog ファイルをプロジェクトに追加し、同じディレクトリをインクルードパスに指定します。リセット時は `rst_n` を 2 クロック以上 Low に保ちます。

- **直接接続** — `i86767_fpu` を使います。`fpu_busy` が Low のときに、オペコード D8～DF の下位 3 ビット、ModR/M、メモリアクセスの有無、実効アドレスを入力し、`cmd_valid` を 1 クロックだけ High にします。`mem_req` ごとに `mem_ready` を 1 クロックだけ返し、要求が解除されてから次の処理に進みます。メモリの読み書きはリトルエンディアンです。
- **SPI 接続** — `i86767_spi` を使います。モード 0、MSB ファーストで、1 フレームは 8 バイトです。SCLK の半周期、チップセレクトのセットアップ時間とホールド時間、フレーム間隔はそれぞれコアクロック 5 周期以上とします。フレーム形式は [host.py](examples/host.py) を参照してください。
- **ホスト側** — `ADDR_W` は 8086/8088 で 20、286 で 24、386～Pentium で 32 に設定します。ESC のデコード、アドレス検査、メモリアクセス、WAIT、例外処理はホスト側で行います。実 CPU に接続するには変換回路が必要です。

環境の保存はリアルモード形式のみ対応しています。例外発生後の命令再開と超越関数の丸めには制限があります。

[AGPL-3.0-only](LICENSE)
