---
title: 因子グラフの数理とLightnav
---

# 因子グラフの数理とLightnav

車輪、LiDAR、GNSSの観測が少しずつ食い違うとき、どの位置を採用すればよいのでしょうか。因子グラフでは、未知の位置姿勢と観測の関係を表し、確率モデルから最適化問題を作ります。このページでは、確率の因子分解から最小二乗問題、非線形最適化、古い状態の周辺化までを順に導きます。

最初の具体例は位置の差だけで読めます。数式の節では、線形代数の行列積、微分、ガウス分布を使います。全体の構成は[アルゴリズムの概要](algorithms.md)、実機の設定は[運用ガイド](../guide/lightnav-guide.md)を参照してください。実装との対応は[コミット`0badb47`](https://github.com/RoboCupper-tsukuchallebu/lightweight-nav-stack/tree/0badb471f3c4ddf0b9e6b58c81aaf5240d8688b3)で確認しています。以下の数値例は説明用で、実測値ではありません。

## 最初に、丸と四角の意味をつかむ {#variables-and-factors}

丸は、求めたい答えを入れる場所です。ロボットなら「ある時刻に、どこにいて、どちらを向いていたか」が答えになります。このページの姿勢グラフで扱う`Pose3`は、向きだけでなく位置も含みます。図では「位置・向き」と書きます。

四角は、答えの候補が観測にどれくらい合っているかを評価する因子です。観測そのものは、車輪が測った移動距離やGNSSが測った位置という既知の値です。因子は、その測定値と丸に入れた候補を比べ、食い違いを計算します。最適化では丸の値を調整し、複数の因子の食い違いを全体として小さくします。

まず、向きは考えず、一直線上の位置だけで考えます。前の位置を`x₀`、後の位置を`x₁`とします。車輪が「1.0 m進んだ」と測ったなら、その因子が計算するずれは`(x₁ − x₀) − 1.0`です。

| 丸に入れる候補 | 前の位置 x₀ | 後の位置 x₁ | 車輪の測定とのずれ |
|---|---:|---:|---:|
| A | 0 m | 1 m | 0 m |
| B | 10 m | 11 m | 0 m |
| C | 10 m | 12 m | 1 m |

車輪の観測だけでは、AとBのどちらも同じように測定値に合います。車輪は移動量を測るので、地図上の出発位置までは決まらないためです。ここに「前の位置は約10 mだった」というGNSS観測を加えると、前の丸に依存する因子で`x₀ − 10`を評価できます。この例では、Bが両方の測定値に合います。

「拘束」は、測定値へ完全一致させる命令ではありません。実際の観測には誤差があるので、どのくらいずれているかと、その観測の不確かさを使って評価します。複数の四角の評価を合わせて、丸の値を求めます。後の[1次元の計算例](#numerical-example)では、食い違う2つの観測から答えを求めます。

## 因子グラフは推定問題の構造を表す {#factorization}

未知の軌跡を`X = {X₀, …, Xₙ}`、取得済みの観測を`Z = {zₖ}`とします。因子グラフは、未知変数のノードと、その変数に依存する関数のノードからなる二部グラフです。関数のノードを「因子」と呼びます。姿勢だけを未知変数にした姿勢グラフは、因子グラフの一種です。一般のSLAMでは、姿勢とランドマークの両方を変数にすることもあります。

[![時間ごとの姿勢と、相対移動・絶対位置の観測因子をつなぐ姿勢グラフ](../assets/images/localization-pose-graph.svg)](../assets/images/localization-pose-graph.svg)

ある観測が関係する姿勢の添字集合を`Iₖ`、その姿勢の部分集合を`X_{Iₖ}`と書きます。軌跡を条件にした観測ノイズの独立性と、移動モデルの分解を仮定すると、ベイズの定理から次の形になります。`p(X₀)`は初期姿勢の事前分布です。観測値は既知なので、`p(Z)`は軌跡に依存しない正規化定数になります。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="事後確率は事前分布と各因子の積に比例する">
  <mrow><mi>p</mi><mo>(</mo><mi>X</mi><mo>∣</mo><mi>Z</mi><mo>)</mo><mo>∝</mo><mi>p</mi><mo>(</mo><msub><mi>X</mi><mn>0</mn></msub><mo>)</mo><munder><mo>∏</mo><mi>k</mi></munder><msub><mi>φ</mi><mi>k</mi></msub><mo>(</mo><msub><mi>X</mi><msub><mi>I</mi><mi>k</mi></msub></msub><mo>;</mo><msub><mi>z</mi><mi>k</mi></msub><mo>)</mo></mrow>
</math>
</div>

例えば、車輪の相対移動因子は2つの時刻の姿勢に依存し、GNSSの位置因子は1つの姿勢に依存します。1つの因子が少数の変数にしか接続しないことが、後述する疎な行列につながります。因子グラフは問題の表現であり、グラフを描くだけで推定が完了するわけではありません。[GTSAMの公式入門](https://gtsam.org/tutorials/intro.html)では、この表現と最適化用の初期値を分けて説明しています。

## MAP推定から重み付き最小二乗へ {#map}

MAP推定は、観測を得た後の事後確率が最大となる軌跡を選びます。対数は単調増加なので、最大化する点を変えません。さらに符号を反転すると最小化に変わり、因子の積はコストの和になります。ここでは事前分布も1つの因子`φ₀`に含めます。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="MAP推定は事後確率の最大化、すなわち各因子の負の対数の和の最小化">
  <mrow><msup><mi>X</mi><mo>∗</mo></msup><mo>=</mo><munder><mtext>arg max</mtext><mi>X</mi></munder><mi>p</mi><mo>(</mo><mi>X</mi><mo>∣</mo><mi>Z</mi><mo>)</mo><mo>=</mo><munder><mtext>arg min</mtext><mi>X</mi></munder><munder><mo>∑</mo><mi>k</mi></munder><mo>[</mo><mo>−</mo><mi>log</mi><msub><mi>φ</mi><mi>k</mi></msub><mo>]</mo></mrow>
</math>
</div>

予測と観測のずれを残差`rₖ`、その共分散を`Σₖ`とします。共分散が状態に依存せず正定値で、残差が零平均のガウス分布に従う場合、状態に依存しない定数を除いて次の目的関数を得ます。状態に依存する共分散を用いるなら、正規化項の`log det Σₖ`も一般には無視できません。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="ガウス因子はマハラノビス距離の負の半分の指数、目的関数はその二乗距離の半分の総和">
  <mtable columnalign="left">
    <mtr><mtd><msub><mi>φ</mi><mi>k</mi></msub><mo>∝</mo><mi>exp</mi><mo>(</mo><mo>−</mo><mfrac><mn>1</mn><mn>2</mn></mfrac><msubsup><mi>r</mi><mi>k</mi><mi>T</mi></msubsup><msubsup><mi>Σ</mi><mi>k</mi><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>r</mi><mi>k</mi></msub><mo>)</mo></mtd></mtr>
    <mtr><mtd><mi>F</mi><mo>(</mo><mi>X</mi><mo>)</mo><mo>=</mo><mfrac><mn>1</mn><mn>2</mn></mfrac><munder><mo>∑</mo><mi>k</mi></munder><msubsup><mi>r</mi><mi>k</mi><mi>T</mi></msubsup><msub><mi>Λ</mi><mi>k</mi></msub><msub><mi>r</mi><mi>k</mi></msub><mo>,</mo><mspace width="1em"/><msub><mi>Λ</mi><mi>k</mi></msub><mo>=</mo><msubsup><mi>Σ</mi><mi>k</mi><mrow><mo>−</mo><mn>1</mn></mrow></msubsup></mtd></mtr>
  </mtable>
</math>
</div>

`Λₖ`は情報行列です。対角共分散の1成分だけを見ると、重みは標準偏差の逆数ではなく`1/σ²`になります。回転のradと並進のmを、単位を考えずに同じ重みで足すことはできません。共分散は尺度と、各成分の相関を与えます。

数値計算では、Cholesky分解`Σₖ = LₖLₖᵀ`によって残差を白色化できます。`Lₖ`はここでは下三角行列です。左から`Lₖ⁻¹`を作用させた残差`eₖ`は、単位と相関を正規化した量になります。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="共分散をエル掛けるエル転置に分解し、白色化残差をエル逆掛ける残差とすると、二乗ノルムがマハラノビス距離になる">
  <mrow><msub><mi>Σ</mi><mi>k</mi></msub><mo>=</mo><msub><mi>L</mi><mi>k</mi></msub><msubsup><mi>L</mi><mi>k</mi><mi>T</mi></msubsup><mo>,</mo><mspace width="1em"/><msub><mi>e</mi><mi>k</mi></msub><mo>=</mo><msubsup><mi>L</mi><mi>k</mi><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>r</mi><mi>k</mi></msub><mo>,</mo><mspace width="1em"/><msup><mrow><mo>‖</mo><msub><mi>e</mi><mi>k</mi></msub><mo>‖</mo></mrow><mn>2</mn></msup><mo>=</mo><msubsup><mi>r</mi><mi>k</mi><mi>T</mi></msubsup><msubsup><mi>Σ</mi><mi>k</mi><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>r</mi><mi>k</mi></msub></mrow>
</math>
</div>

センサーごとの尤度をこの形で個別に掛け合わせる場合、ノイズの条件付き独立性を仮定しています。同じセンサーデータから作った2つの推定値を独立と扱うと、情報を二重に数えて過信することがあります。相関を含む観測をまとめて1つの因子にする表現も可能です。個々の因子の共分散を正しく設定することと、因子間の相関を正しく扱うことは別の問題です。

## 1次元の例で重みを計算する {#numerical-example}

未知の位置`x`を2回測り、`z₁ = 1.0 m`、`z₂ = 1.2 m`を得たとします。標準偏差はそれぞれ`σ₁ = 0.1 m`、`σ₂ = 0.2 m`です。2観測は独立で、事前分布は一定とします。この例ではガウス尤度の積が正規化できるので、事後分布を求められます。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="目的関数は100掛ける位置と1の差の二乗と25掛ける位置と1.2の差の二乗の和の半分。微分を零にすると125xマイナス130が零">
  <mtable columnalign="left">
    <mtr><mtd><mi>F</mi><mo>(</mo><mi>x</mi><mo>)</mo><mo>=</mo><mfrac><mn>1</mn><mn>2</mn></mfrac><mo>[</mo><mn>100</mn><msup><mrow><mo>(</mo><mi>x</mi><mo>−</mo><mn>1.0</mn><mo>)</mo></mrow><mn>2</mn></msup><mo>+</mo><mn>25</mn><msup><mrow><mo>(</mo><mi>x</mi><mo>−</mo><mn>1.2</mn><mo>)</mo></mrow><mn>2</mn></msup><mo>]</mo></mtd></mtr>
    <mtr><mtd><mfrac><mrow><mi>d</mi><mi>F</mi></mrow><mrow><mi>d</mi><mi>x</mi></mrow></mfrac><mo>=</mo><mn>100</mn><mo>(</mo><mi>x</mi><mo>−</mo><mn>1.0</mn><mo>)</mo><mo>+</mo><mn>25</mn><mo>(</mo><mi>x</mi><mo>−</mo><mn>1.2</mn><mo>)</mo><mo>=</mo><mn>125</mn><mi>x</mi><mo>−</mo><mn>130</mn><mo>=</mo><mn>0</mn></mtd></mtr>
  </mtable>
</math>
</div>

長さはmで数値化しています。微分を零にすると、推定値と事後標準偏差は次のようになります。標準偏差が半分の第1観測は、4倍の重みを持ちます。単純平均の`1.1 m`よりも、第1観測に近い値になる理由です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="推定位置は重み付き平均で1.04メートル。事後標準偏差は125分の1の平方根で約0.0894メートル">
  <mtable columnalign="left">
    <mtr><mtd><msup><mi>x</mi><mo>∗</mo></msup><mo>=</mo><mfrac><mrow><mn>100</mn><mo>×</mo><mn>1.0</mn><mo>+</mo><mn>25</mn><mo>×</mo><mn>1.2</mn></mrow><mrow><mn>100</mn><mo>+</mo><mn>25</mn></mrow></mfrac><mo>=</mo><mn>1.04</mn><mspace width="0.3em"/><mtext>m</mtext></mtd></mtr>
    <mtr><mtd><msub><mi>σ</mi><mtext>post</mtext></msub><mo>=</mo><msqrt><mfrac><mn>1</mn><mrow><mn>100</mn><mo>+</mo><mn>25</mn></mrow></mfrac></msqrt><mo>≈</mo><mn>0.0894</mn><mspace width="0.3em"/><mtext>m</mtext></mtd></mtr>
  </mtable>
</math>
</div>

この標準偏差は、上記の独立ガウスモデルが正しいときの値です。共通のバイアスがある観測を何度も足しても、同じ計算で真の誤差まで小さくなるとは限りません。

## 位置姿勢はSE(3)の上で更新する {#manifold}

LightnavのグラフはGTSAMの`Pose3`を使います。姿勢`Xᵢ`は回転`Rᵢ`と並進`tᵢ`からなる剛体変換で、`SE(3)`に属します。回転行列は直交性と行列式1の条件を満たす必要があります。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="姿勢は回転行列と並進を持つ4行4列の剛体変換。回転転置掛ける回転が単位行列、回転の行列式は1">
  <mrow><msub><mi>X</mi><mi>i</mi></msub><mo>=</mo><mo>[</mo><mtable><mtr><mtd><msub><mi>R</mi><mi>i</mi></msub></mtd><mtd><msub><mi>t</mi><mi>i</mi></msub></mtd></mtr><mtr><mtd><msup><mn>0</mn><mi>T</mi></msup></mtd><mtd><mn>1</mn></mtd></mtr></mtable><mo>]</mo><mo>∈</mo><mi>SE</mi><mo>(</mo><mn>3</mn><mo>)</mo><mo>,</mo><mspace width="1em"/><msubsup><mi>R</mi><mi>i</mi><mi>T</mi></msubsup><msub><mi>R</mi><mi>i</mi></msub><mo>=</mo><mi>I</mi><mo>,</mo><mspace width="1em"/><mi>det</mi><msub><mi>R</mi><mi>i</mi></msub><mo>=</mo><mn>1</mn></mrow>
</math>
</div>

行列要素をそのまま足すと、正しい回転から外れます。そこで6次元の局所座標で小さな修正`δᵢ`を求め、姿勢へ戻します。以下は右から更新する一つの規約です。`Exp`はリー群の指数写像、ハット記号は6次元ベクトルをリー代数の行列に変換する操作です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="回転3成分、並進3成分の局所増分を指数写像で姿勢の右から掛けて更新する">
  <mrow><msub><mi>δ</mi><mi>i</mi></msub><mo>=</mo><mo>(</mo><mi>δθ</mi><mo>,</mo><mi>δt</mi><mo>)</mo><mo>∈</mo><msup><mi>ℝ</mi><mn>6</mn></msup><mo>,</mo><mspace width="1em"/><msub><mi>X</mi><mi>i</mi></msub><mo>⊕</mo><msub><mi>δ</mi><mi>i</mi></msub><mo>=</mo><msub><mi>X</mi><mi>i</mi></msub><mi>Exp</mi><mo>(</mo><mover><msub><mi>δ</mi><mi>i</mi></msub><mo>^</mo></mover><mo>)</mo></mrow>
</math>
</div>

Lightnavのノイズ設定もGTSAMに合わせて「回転xyz、並進xyz」の順です。局所並進成分は地図座標の並進差を直接足す量ではありません。また、GTSAMの実際の局所座標はビルド時の設定にも依存します。ここでは理論の説明に指数・対数写像を使い、実装の因子は`Local(measured, predicted)`というGTSAMの規約に従う、と区別します。

例えば相対姿勢の観測を`Zᵢⱼ`とすると、予測相対姿勢は`Xᵢ⁻¹Xⱼ`です。両者のずれを原点近傍の6次元ベクトルへ戻します。一方、水平GNSS残差は位置の2成分だけです。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="相対姿勢残差は測定相対姿勢の逆と予測相対姿勢の積の対数。GNSS残差は水平位置と測定値の差">
  <mtable columnalign="left">
    <mtr><mtd><msub><mi>r</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo>=</mo><mi>Log</mi><mo>(</mo><msubsup><mi>Z</mi><mrow><mi>i</mi><mi>j</mi></mrow><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msubsup><mi>X</mi><mi>i</mi><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>X</mi><mi>j</mi></msub><mo>)</mo><mo>∈</mo><msup><mi>ℝ</mi><mn>6</mn></msup></mtd></mtr>
    <mtr><mtd><msub><mi>r</mi><mrow><mtext>GNSS</mtext><mo>,</mo><mi>i</mi></mrow></msub><mo>=</mo><mo>[</mo><mtable><mtr><mtd><msub><mi>t</mi><mrow><mi>i</mi><mo>,</mo><mi>x</mi></mrow></msub><mo>−</mo><msub><mi>z</mi><mi>x</mi></msub></mtd></mtr><mtr><mtd><msub><mi>t</mi><mrow><mi>i</mi><mo>,</mo><mi>y</mi></mrow></msub><mo>−</mo><msub><mi>z</mi><mi>y</mi></msub></mtd></mtr></mtable><mo>]</mo><mo>∈</mo><msup><mi>ℝ</mi><mn>2</mn></msup></mtd></mtr>
  </mtable>
</math>
</div>

共分散は、残差が使う局所座標と同じ座標系・成分順で与える必要があります。回転のパラメータ化を変えた共分散を、そのまま流用することはできません。[GTSAMのBetweenFactor解説](https://borglab.github.io/gtsam/betweenfactor/)が、この残差と座標系の関係を説明しています。

## 非線形問題を線形化して解く {#optimization}

白色化残差をすべて縦に積んだベクトルを`e`とします。現在の推定値の近くで、局所増分`δ`に対するヤコビアンを`A`とおけば、1次近似を作れます。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="局所更新後の白色化残差を現在の残差とヤコビアン掛ける増分で近似し、その二乗ノルムを最小化する">
  <mrow><mi>e</mi><mo>(</mo><mi>X</mi><mo>⊕</mo><mi>δ</mi><mo>)</mo><mo>≈</mo><mi>e</mi><mo>(</mo><mi>X</mi><mo>)</mo><mo>+</mo><mi>A</mi><mi>δ</mi><mo>,</mo><mspace width="1em"/><munder><mi>min</mi><mi>δ</mi></munder><mfrac><mn>1</mn><mn>2</mn></mfrac><msup><mrow><mo>‖</mo><mi>e</mi><mo>+</mo><mi>A</mi><mi>δ</mi><mo>‖</mo></mrow><mn>2</mn></msup></mrow>
</math>
</div>

二乗を展開して`δ`で微分すると、`Aᵀ(e + Aδ) = 0`になります。これを整理したものが、ガウス・ニュートン法の正規方程式です。`H`はこの段階での近似ヘッセ行列、`g`は勾配です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="ガウス・ニュートン法の正規方程式。ヘッセ近似はヤコビアン転置掛けるヤコビアン、勾配はヤコビアン転置掛ける残差">
  <mrow><mi>H</mi><mi>δ</mi><mo>=</mo><mo>−</mo><mi>g</mi><mo>,</mo><mspace width="1em"/><mi>H</mi><mo>=</mo><msup><mi>A</mi><mi>T</mi></msup><mi>A</mi><mo>,</mo><mspace width="1em"/><mi>g</mi><mo>=</mo><msup><mi>A</mi><mi>T</mi></msup><mi>e</mi></mrow>
</math>
</div>

相対移動因子の行には、関係する2姿勢の列だけが現れます。そのため`A`や`H`の多くは零になり、疎行列の分解を使えます。実際の計算では、逆行列を明示的に作るのでなく、Cholesky分解やQR分解などで連立方程式を解きます。特に正規方程式を作ると条件数が悪化するため、数値安定性と計算量を考えて分解法を選びます。

初期値が遠いと1次近似が不正確になり、大きな更新で悪化することがあります。Levenberg–Marquardt法は、正の減衰係数`λ`と、単位行列やヘッセ行列の対角成分から作る`D`を加えます。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="レーベンバーグ・マーカート法ではヘッセ近似にラムダ掛ける減衰行列を加えて更新量を求める">
  <mrow><mo>(</mo><mi>H</mi><mo>+</mo><mi>λ</mi><mi>D</mi><mo>)</mo><mi>δ</mi><mo>=</mo><mo>−</mo><mi>g</mi></mrow>
</math>
</div>

予測した改善と実際の改善を比較し、更新の採否と`λ`を調整します。減衰は局所近似の不安定さを抑えますが、正しいデータ対応や大域最適解を保証しません。Lightnavではオンラインに増分平滑化、履歴のバッチ最適化にLMを使います。[GTSAMのLM設定](https://borglab.github.io/gtsam/levenbergmarquardtparams/)と、[iSAM2の原著](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.html)を参照してください。iSAM2はBayes treeを使い、必要な部分の再線形化と分解結果の再利用を行うため、毎回すべてをバッチで解く処理とは異なります。

## Huber損失で外れ値の影響を抑える {#robust-loss}

通常の二乗コストでは、大きな誤差が急激に強く効きます。白色化残差のノルムを`s = ‖eₖ‖`、切替点を`k > 0`として、Huber損失は次の形になります。この節の`k`は閾値で、前節までの因子番号とは別です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="Huber損失は残差ノルムが閾値以下なら二乗の半分、閾値を超えたら閾値掛ける残差ノルムから閾値二乗の半分を引く">
  <mrow><msub><mi>ρ</mi><mi>k</mi></msub><mo>(</mo><mi>s</mi><mo>)</mo><mo>=</mo><mo>{</mo><mtable columnalign="left left"><mtr><mtd><mfrac><mn>1</mn><mn>2</mn></mfrac><msup><mi>s</mi><mn>2</mn></msup></mtd><mtd><mtext>if </mtext><mi>s</mi><mo>≤</mo><mi>k</mi></mtd></mtr><mtr><mtd><mi>k</mi><mo>(</mo><mi>s</mi><mo>−</mo><mfrac><mi>k</mi><mn>2</mn></mfrac><mo>)</mo></mtd><mtd><mtext>if </mtext><mi>s</mi><mo>&gt;</mo><mi>k</mi></mtd></mtr></mtable></mrow>
</math>
</div>

小さな誤差には通常の二乗を使い、大きな誤差には線形に増えるコストを使います。残差ブロックを一括で重み付けするIRLSの見方では、次の重みを繰り返し更新し、残差とヤコビアンを`√w`倍して最小二乗を解きます。`s = 0`では重みを1とします。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="Huberの反復再重み付けでは残差が正のとき重みは1と閾値割る残差ノルムの小さい方">
  <mrow><mi>w</mi><mo>(</mo><mi>s</mi><mo>)</mo><mo>=</mo><mfrac><mrow><msubsup><mi>ρ</mi><mi>k</mi><mo>′</mo></msubsup><mo>(</mo><mi>s</mi><mo>)</mo></mrow><mi>s</mi></mfrac><mo>=</mo><mi>min</mi><mo>(</mo><mn>1</mn><mo>,</mo><mfrac><mi>k</mi><mi>s</mi></mfrac><mo>)</mo><mspace width="1em"/><mo>(</mo><mi>s</mi><mo>&gt;</mo><mn>0</mn><mo>)</mo></mrow>
</math>
</div>

ここでの閾値はmの誤差そのものではなく、白色化後の無次元量に対する値です。外れ値の影響が零になるわけではなく、誤った対応が多数あれば推定は崩れます。観測の採否を決めるゲートと、採用後の影響を和らげるロバスト損失は役割が違います。GTSAMの[Huberモデル](https://gtsam.org/doxygen/a05243.html)と、Lightnavの`robust()`が対応します。

## 可観測性とゲージ自由度 {#observability}

相対姿勢の因子しかなければ、すべての姿勢へ同じ剛体変換を左から掛けても、姿勢間の相対変換は変わりません。したがって、絶対的な原点と向きが決まらず、線形化した問題にも零空間が残ります。これがゲージ自由度です。十分な拘束がなければ、`H`は特異になります。

初期姿勢のpriorや絶対観測は、この自由度を拘束します。ただし、有限の共分散を持つpriorは柔らかな拘束です。GNSSの水平位置だけでは、高さや3次元の向きすべてを決められません。どの自由度が決まるかは、因子の種類だけでなく、運動や観測配置にも依存します。

長い平面の壁などでは、LiDAR照合も方向によって情報が弱くなります。行列が数値的に解けること、ノードが多数あること、推定精度が高いことは同じではありません。因子の重みを強くするだけでは、存在しない観測情報を増やせません。背景は[Factor Graphs for Robot Perception](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.html)の非線形最適化・多様体・疎構造の議論につながります。

## 固定時間窓では古い状態を周辺化する {#marginalization}

状態を増やし続けると計算量とメモリが増えます。Lightnavは既定30秒の固定時間窓を使います。ただし古いノードと因子を単に消すと、それまでの観測情報も失います。古い変数を消去し、保持する変数の境界に情報をまとめます。

線形化した二次コストを、古い増分`δₒ`と保持する増分`δᵣ`に分けます。添字`o`はold、`r`はretainedです。勾配の符号は、前述の`Hδ = −g`と同じ規約です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="古い変数と保持する変数へ分割したヘッセ行列のブロック正規方程式">
  <mrow><mo>[</mo><mtable><mtr><mtd><msub><mi>H</mi><mrow><mi>o</mi><mi>o</mi></mrow></msub></mtd><mtd><msub><mi>H</mi><mrow><mi>o</mi><mi>r</mi></mrow></msub></mtd></mtr><mtr><mtd><msub><mi>H</mi><mrow><mi>r</mi><mi>o</mi></mrow></msub></mtd><mtd><msub><mi>H</mi><mrow><mi>r</mi><mi>r</mi></mrow></msub></mtd></mtr></mtable><mo>]</mo><mo>[</mo><mtable><mtr><mtd><msub><mi>δ</mi><mi>o</mi></msub></mtd></mtr><mtr><mtd><msub><mi>δ</mi><mi>r</mi></msub></mtd></mtr></mtable><mo>]</mo><mo>=</mo><mo>−</mo><mo>[</mo><mtable><mtr><mtd><msub><mi>g</mi><mi>o</mi></msub></mtd></mtr><mtr><mtd><msub><mi>g</mi><mi>r</mi></msub></mtd></mtr></mtable><mo>]</mo></mrow>
</math>
</div>

`Hₒₒ`が可逆なら、第1行から`δₒ = −Hₒₒ⁻¹(gₒ + Hₒᵣδᵣ)`を得ます。第2行へ代入すると、保持する変数だけの方程式になります。これがSchur補行列による消去です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="周辺化後の情報行列はHrrからHro Hoo逆 Horを引き、勾配はgrからHro Hoo逆 goを引く。保持変数はこの縮約した正規方程式を解く">
  <mtable columnalign="left">
    <mtr><mtd><mover><mi>H</mi><mo>¯</mo></mover><mo>=</mo><msub><mi>H</mi><mrow><mi>r</mi><mi>r</mi></mrow></msub><mo>−</mo><msub><mi>H</mi><mrow><mi>r</mi><mi>o</mi></mrow></msub><msubsup><mi>H</mi><mrow><mi>o</mi><mi>o</mi></mrow><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>H</mi><mrow><mi>o</mi><mi>r</mi></mrow></msub></mtd></mtr>
    <mtr><mtd><mover><mi>g</mi><mo>¯</mo></mover><mo>=</mo><msub><mi>g</mi><mi>r</mi></msub><mo>−</mo><msub><mi>H</mi><mrow><mi>r</mi><mi>o</mi></mrow></msub><msubsup><mi>H</mi><mrow><mi>o</mi><mi>o</mi></mrow><mrow><mo>−</mo><mn>1</mn></mrow></msubsup><msub><mi>g</mi><mi>o</mi></msub><mo>,</mo><mspace width="1em"/><mover><mi>H</mi><mo>¯</mo></mover><msub><mi>δ</mi><mi>r</mi></msub><mo>=</mo><mo>−</mo><mover><mi>g</mi><mo>¯</mo></mover></mtd></mtr>
  </mtable>
</math>
</div>

確率としては、不要な変数を積分する操作が周辺化です。

<div class="math-block">
<math xmlns="http://www.w3.org/1998/Math/MathML" display="block" aria-label="保持変数の周辺事後分布は古い変数について同時事後分布を積分して求める">
  <mrow><mi>p</mi><mo>(</mo><msub><mi>δ</mi><mi>r</mi></msub><mo>∣</mo><mi>Z</mi><mo>)</mo><mo>=</mo><mo>∫</mo><mi>p</mi><mo>(</mo><msub><mi>δ</mi><mi>o</mi></msub><mo>,</mo><msub><mi>δ</mi><mi>r</mi></msub><mo>∣</mo><mi>Z</mi><mo>)</mo><mspace width="0.3em"/><mi>d</mi><msub><mi>δ</mi><mi>o</mi></msub></mrow>
</math>
</div>

線形ガウスの場合、平方完成でこの積分を計算すると、上のSchur補行列と同じ二次形式が残ります。古い変数について二次コストを最小化して消去する操作とも、保持変数に依存しない定数を除いて一致します。一般の非線形問題では、積分と最小化は同じ操作ではありません。線形化した近傍のガウス近似として理解する必要があります。

消去すると、以前は直接つながっていなかった保持変数の間にも結合が生まれます。これがfill-inです。また、境界へ集約された非線形観測を、後から自由に再線形化できるわけではありません。窓外の過去全体を再修正する処理とは区別します。[GTSAMの固定時間窓の解説](https://borglab.github.io/gtsam/kalmanfilteringandsmoothing/#nonlinear-fixed-lag-smoothing-in-gtsam)は、増分版がiSAM2のBayes treeと古い葉の周辺化を使うことを示しています。

## Lightnavの因子と理論の対応 {#implementation}

以下は[pose_graph.cpp](https://github.com/RoboCupper-tsukuchallebu/lightweight-nav-stack/blob/0badb471f3c4ddf0b9e6b58c81aaf5240d8688b3/src/lightnav_localization/src/pose_graph.cpp)との対応です。観測ごとに残差の次元、座標系、不確かさの作り方が異なります。

| 実装 | 拘束と不確かさ |
|---|---|
| `add_first_node()` | `PriorFactor<Pose3>`で初期姿勢に有限の共分散を持つpriorを置く。 |
| `add_node_with_wheel_factor()` | 平面移動を3Dへ持ち上げた`BetweenFactor<Pose3>`。移動距離などから標準偏差を決め、滑り判定時にはロバスト化する。 |
| `add_lidar_odometry_factor()` | 相対姿勢の`BetweenFactor<Pose3>`。入力された6×6情報行列を`Gaussian::Information()`へ渡す。 |
| `add_rotation_factor()` | yawを主に拘束する`BetweenFactor<Pose3>`。roll・pitchの標準偏差を100 rad、並進を1000 mにして弱める。厳密な1次元yaw因子ではない。 |
| `add_map_factor()` | 地図照合姿勢を`PriorFactor<Pose3>`とし、情報行列とHuber損失を使う。 |
| `add_gps_factor()` | 独自の`HorizontalGpsFactor`で水平位置2成分だけを拘束する。対角標準偏差とHuber損失を使い、高度はこの因子に含めない。 |
| `add_ground_vehicle_factors()` | 設定した標準偏差が正なら`LevelAttitudeFactor`と`HeightFactor`を追加する。水平姿勢・基準高さへの弱い仮定を表す。 |

GICP由来の情報行列は、照合でどの方向がどれだけ決まるかを表します。一律の位置標準偏差と同じものではありません。実装の6成分の順序や座標系に合わせる必要があります。

オンライン更新は`IncrementalFixedLagSmoother`です。一方、mappingで履歴を記録した場合は、窓外の因子と姿勢を別途保持し、`batch_optimize()`でLMを使います。`save_map`で行うループ閉じ込みも、この履歴側の処理です。固定時間窓が古い姿勢を取り出してオンラインで再最適化している、と解釈すると実装を読み違えます。

## 理解チェック {#questions}

1. 標準偏差を半分にすると、対角ガウス因子の重みは何倍になりますか。
2. 姿勢行列の要素を直接足して更新すると、何が問題になりますか。
3. 相対移動因子をいくら増やしても、絶対的な原点が決まらないのはなぜですか。
4. 古いノードをそのまま削除することと、周辺化することはどう違いますか。
5. Huber損失を使えば、誤った観測の影響は完全になくなりますか。

<details markdown="1">
<summary>回答を確認する</summary>

1. 4倍です。重みは`1/σ²`です。
2. 回転行列の直交性や行列式1を保てないためです。局所座標で増分を求め、姿勢の多様体へ戻します。
3. すべての姿勢へ同じ剛体変換を掛けても相対変換が変わらない、ゲージ自由度があるためです。
4. そのまま削除すると過去の観測情報を失います。周辺化では、線形化した境界因子へ情報をまとめます。
5. なくなりません。大きな残差の影響を弱めますが、不正な対応や系統的な誤差を解消する保証はありません。

</details>

## 参考文献 {#references}

- Frank Dellaert, [Factor Graphs and GTSAM: A Hands-on Introduction](https://gtsam.org/tutorials/intro.html)。因子グラフ、MAP推定、GTSAMの基本例。
- Frank Dellaert and Michael Kaess, [Factor Graphs for Robot Perception](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.html), Foundations and Trends in Robotics, 2017。疎な非線形最適化と多様体を含む背景理論。
- Michael Kaess et al., [iSAM2: Incremental Smoothing and Mapping Using the Bayes Tree](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.html), IJRR, 2012。増分最適化とBayes tree。
- GTSAM, [Kalman Filtering and Smoothing by Elimination](https://borglab.github.io/gtsam/kalmanfilteringandsmoothing/)。消去、フィルタ、固定時間窓の関係。
- GTSAM, [BetweenFactor](https://borglab.github.io/gtsam/betweenfactor/)、[LevenbergMarquardtParams](https://borglab.github.io/gtsam/levenbergmarquardtparams/)、[Huber](https://gtsam.org/doxygen/a05243.html)。残差の座標規約、減衰、ロバスト重みの参照資料。

[アルゴリズムの概要へ](algorithms.md) · [運用ガイドへ](../guide/lightnav-guide.md)
