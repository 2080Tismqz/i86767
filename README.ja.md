# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

i86767 は Verilog で記述した独立型 x87 系 80 ビットハードウェア浮動小数点コプロセッサです。80 ビットのスタックレジスタを 8 本（`ST(0)`–`ST(7)`）備えており、ソフト CPU への直結ほか、SPI ラッパ（`i86767_spi`）経由で別 FPGA にも実装できます。

## v0.3.0（80 MHz 対応パイプライン化）

- **16-DSP 64×64 パイプライン乗算器**に加え、仮数桁合わせ・下溢シフト・並列丸め加算器を分割し、Radix-4 除算・平方根を `3×D` / `3×R+1` 並列試行減算（単一キャリーチェーン段）に刷新しました。
- Zynq-7020（`xc7z020clg400-2`、Vivado 2026.1）において **80.0 MHz タイミング違反ゼロ（`WNS = +0.325 ns`、`WHS = +0.105 ns`、実効 Fmax `82.14 MHz`、16,870 Slice LUT / 16 DSP48E1 / 2 BRAM36）** で動作します。

## シミュレーション

Debian / Ubuntu では Icarus Verilog のみで全テストを実行できます（実機不要）：

    sudo apt install python3 iverilog
    python3 test.py

Windows では Vivado XSim も利用できます：

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux での SPI 使用例

[double.py](examples/double.py) は 21 を読み込み、`FADD ST(0), ST(0)` で 2 倍にしてメモリに書き戻します（`42` を出力）。`/dev/spidev0.0` の権限を確認し、FPGA リセット後に実行してください：

    sudo apt install python3-spidev
    python3 examples/double.py

## 組み込み方

`rtl/` 内の `.v` ファイルをプロジェクトに追加し、`rtl/` をインクルードパスに指定します。リセット時は `rst_n` を 2 クロック以上 Low に保ちます。

- **直接接続（`i86767_fpu`）** — `fpu_busy` が Low のときに、D8～DF の下位 3 ビット、ModR/M、メモリアクセス有無、実効アドレスを入力して `cmd_valid` を 1 クロック High にします。`mem_req` ごとに `mem_ready` を 1 クロック返し、要求が下がってから次を処理します（リトルエンディアン）。
- **SPI 接続（`i86767_spi`）** — モード 0、MSB ファースト、1 フレーム 8 バイト。SCLK 半周期・CS セットアップ/ホールド・フレーム間隔はコアクロック 5 周期以上確保してください（[host.py](examples/host.py) 参照）。
- **ホスト側** — `ADDR_W` は 8086/8088 で 20、286 で 24、386～Pentium で 32 に設定します。

## 実機測定値 vs 理想値 vs `TetriumDX` / `z486`（80 MHz 同周波数比較）

MicroPhase Mizar Z7（`xc7z020clg400-2`、80.0 MHz 1:1 クロック）での **実機 `RDTSC` 測定値** と **演算器単体の理想値**、および公開されている `TetriumDX`（80 MHz 換算）・`z486` との比較：

| 項目 | `i86767` v0.3.0 **80 MHz 実機測定値** | `i86767` v0.3.0 **80 MHz 理想値（演算器単体）** | `TetriumDX` 内蔵 FPU（80 MHz 基準） | `z486` 内蔵 FPU（EU3） |
|---|---|---|---|---|
| 形態 | 独立ハードウェア IP（直結 / L1 融合 / SPI） | 同左 | 8 段 CPU に密結合（BRAM マイクロコード） | CPU に密結合 |
| 精度 | 完全 80 ビット（算術・超越 640 ベクタ 0-ULP、BCD） | 同左 | 完全 80 ビット（超越関数に 3–12% の 1-ULP 差） | 53 ビット倍精度サブセット |
| 面積 | 16,870 LUT + 16 DSP + 2 BRAM（XC7Z020） | 同左 | ~6.3k LUT + ~21 DSP（Artix-7 増分）/ ~3.7k ALM | ~5.1k ALM（Cyclone V） |
| `FADD + FMUL` | 混合ベンチ **25.01 MFLOPS** / 有限正規化ループ **9.89 MFLOPS** | 正規化 `FADD=7, FMUL=9`（**10.00 MFLOPS**）、特殊値 `2–3` サイクル | `FADD=4, FMUL=4`（**20.00 MFLOPS**） | — |
| `FDIV`（24b / 53b / 64b） | ループ込み **20.0–22.0 / 36.0 / 42.0 サイクル**（24b **4.00 Mops/s**） | 単体 **~19 / 33 / 39 サイクル**（バス版 33 / 47 / 53） | **29 / 58 / 69 サイクル**（Radix-2） | — |
| `FSQRT`（24b / 53b / 64b） | `FDIV+FSQRT+FADD(64b)` 実測 **2.791 MFLOPS**（`86.0`/組） | 単体 **18 / 33 / 38 サイクル**（3 演算組 `84` = **2.857 MFLOPS**） | **28 / 57 / 68 サイクル**（3 演算組 `141` = 1.702 MFLOPS） | — |
| `FPTAN + FPATAN` | 実測 `196.0 サイクル/対` — **816.33 Kops/s**（ループ込み） | 同ループ sim **817.57 Kops/s**、単体 `~180 サイクル/対`（**888.9 Kops/s**） | 単体平均 **262 サイクル/対**（`103+159`、610.7 Kops/s） | — |

`TetriumDX` は BRAM マイクロコード共有により約 1/3 の LUT 面積で `FADD`/`FMUL` を 4 サイクルで実行します。一方、`i86767` は **80 MHz** 動作に対応したことで、並列試行減算 Radix-4 と専用 CORDIC/BKM ハードウェアにより **`FDIV`（1.53×–1.77× 高速）・`FSQRT`（1.56×–1.79× 高速）・`FPTAN+FPATAN`（1.34×–1.46× 高速・0-ULP）** の実時間スループットで上回ります。

単体バス版の環境保存はリアルモード形式のみ対応しています。例外発生後の命令再開と極端な引数の超越関数丸めには制限があります。

[Apache-2.0](LICENSE)
