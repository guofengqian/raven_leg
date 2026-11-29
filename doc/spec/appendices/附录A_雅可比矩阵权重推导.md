> 返回总目录：[paper_spec.md](../../paper_spec.md) | 正文对应：[第 1 章 §1.2.1](../01_运动学建模.md#121-足端单点运动学位置雅可比与导数) · [§1.2.3](../01_运动学建模.md#123-接触力向广义力映射-q_c--j_ct-f_c式-10)

# 附录 A 足端位置关于广义坐标的雅可比（J_tip）：列向量的两重物理意义

> 本附录从**两重物理意义**出发，解释 [第 1 章 §1.2.1](../01_运动学建模.md#121-足端单点运动学位置雅可比与导数) 与 [§1.2.3](../01_运动学建模.md#123-接触力向广义力映射-q_c--j_ct-f_c式-10) 中 \(J_{\text{tip}}(\mathbf{q})\)  第 \(j\) 列 \(\mathbf{c}_j\) 的物理来源；（极限特例验算见 [第 8 章 §8.2.1](../08_硬件设计验证与里程碑映射.md#821-step-1-雅可比极限特例验算)）。

---

## A.1 第一重：第 \(j\) 个广义速度取单位值（\(1\ \text{m/s}\) 或 \(1\ \text{rad/s}\)）时的足端线速度

![图 A.1 六列来源总览（示例：第 1、5 列）](../assets/fig_a_0_algebra_v7.svg)

> **杆臂与旋转阵**：\(\mathbf r_j=\mathbf p_{\text{tip}}-\mathbf p_{c(j)}\)，铰点 \(c(j)\) 在 \(j=1,2,3,4\) 时取 \(O_B\equiv J_1\)、\(j=5\) 取踝关节 \(J_2\)、\(j=6\) 取趾关节 \(J_3\)；逆时针 \(90^\circ\) 旋转阵 \(R(\pi/2)=\begin{bmatrix}0&-1\\1&0\end{bmatrix}\)，满足 \(R(\pi/2)\mathbf r_j=(-r_{j,y},\ r_{j,x})^T\)，与把 \(\mathbf r_j\) 补零到三维后的叉积 \(\mathbf e_z\times\mathbf r_j\) 等价。

由 \(\mathbf{p}_{\text{tip}}=[q_1,\ q_2]^T+\sum_{i=1}^{4}l_i[\cos\alpha_i,\ \sin\alpha_i]^T\) 逐项求偏导：

$$
\frac{\partial\mathbf{p}_{\text{tip}}}{\partial q_j}=\sum_{i=1}^{4}l_i\begin{bmatrix}-\sin\alpha_i\\ \cos\alpha_i\end{bmatrix}\frac{\partial\alpha_i}{\partial q_j},\qquad j=1,\dots,6
$$

其中 \(\partial\alpha_i/\partial q_j\) 只在第 \(j\) 个坐标的下游杆上取 \(1\)（\(\alpha_1=q_3+q_4\)、\(\alpha_2=\alpha_1+q_5\)、\(\alpha_3=\alpha_2+\theta_3\)、\(\alpha_4=\alpha_3+q_6\)），求和恰为下游各段矢量之和 \(\mathbf{p}_{\text{tip}}-\mathbf{p}_{c(j)}\)，左乘 \(R(\pi/2)\) 即得第 \(j\) 列 \(\mathbf{c}_j\)。

由速度映射 \(\dot{\mathbf{p}}_{\text{tip}} = \sum_{j=1}^{6}\dot{q}_j\,\mathbf{c}_j\)，仅令 \(\dot{q}_j = 1\)、其余广义速度为 \(0\) 时，足端线速度矢量即等于第 \(j\) 列 \(\mathbf{c}_j = \frac{\partial\mathbf{p}_{\text{tip}}}{\partial q_j}\)。

### A.1.1 平动列（\(j=1,2\)）：世界系基向量

![图 A.2 第 1 列（平动列）速度贡献：沿 +X 刚性平移的足端线速度](../assets/fig_a_1_trans_v8.svg)

\(q_1,q_2\) 在 \(\mathbf p_{\text{tip}}\) 中只以 \([q_1,\ q_2]^T\) 线性出现，故两列偏导恒为基向量 \(\mathbf e_x,\mathbf e_y\)，与腿部构型无关。

- **第 1 列**：当 \(\dot{q}_1 = 1\ \text{m/s}\)、其余广义速度分量均为 \(0\) 时，足端线速度沿世界系 \(+X\) 方向，大小 \(1\ \text{m/s}\)。
- **第 2 列**：当 \(\dot{q}_2 = 1\ \text{m/s}\)、其余广义速度分量均为 \(0\) 时，足端线速度沿世界系 \(+Y\) 方向，大小 \(1\ \text{m/s}\)。

$$
\textcolor{#ea580c}{\frac{\partial\mathbf{p}_{\text{tip}}}{\partial q_1}}
= \mathbf{e}_x = \begin{bmatrix} 1 \\ 0 \end{bmatrix}, \qquad
\textcolor{#ea580c}{\frac{\partial\mathbf{p}_{\text{tip}}}{\partial q_2}}
= \mathbf{e}_y = \begin{bmatrix} 0 \\ 1 \end{bmatrix},
\qquad j = 1, 2
$$

### A.1.2 转动列（\(j=3,4,5,6\)）：杆臂逆时针旋转 \(90^\circ\)

![图 A.3 转动列（第 3–6 列，以第 5 列为示例）速度贡献：绕各自铰点、杆臂逆时针旋转 \(90^\circ\) 的足端切向线速度](../assets/fig_a_2_rot_v7.svg)

- **第 3、4 列**：当 \(\dot q_3=1\ \text{rad/s}\)（等价情形 \(\dot q_4=1\ \text{rad/s}\)）、其余为 \(0\) 时，足端绕 \(O_B\equiv J_1\) 作圆周运动，线速度沿杆臂逆时针切线方向，大小 \(\lVert\mathbf r_3\rVert=\lVert\mathbf r_4\rVert\)（\(1\ \text{rad/s}\times\) 杆臂）。
- **第 5 列**：结构同第 3、4 列，绕踝关节 \(J_2\)，大小 \(\lVert\mathbf r_5\rVert\)（\(1\ \text{rad/s}\times\) 杆臂，只含下游 \(l_2\!\sim\!l_4\)，见下注）。

> **第 5 列为何只含下游杆** \(l_2 \sim l_4\)：仅改变 \(q_5\) 时，只有踝关节 \(J_2\) 下游的 \(l_2 \sim l_4\) 会被带动（对应绝对角 \(\alpha_2 \sim \alpha_4\) 均含 \(+q_5\)，求导系数为 \(1\)）；上游大腿 \(l_1\) 静止不动（\(\alpha_1\) 不含 \(q_5\)，求导为 \(0\)），三段下游杆的矢量和即杆臂 \(\mathbf{r}_5 = \sum_{i=2}^4 [l_i\cos\alpha_i,\ l_i\sin\alpha_i]^T = \mathbf{p}_{\text{tip}} - \mathbf{p}_2\)。

- **第 6 列**：结构同第 3、4 列，绕趾关节 \(J_3\)，大小 \(\lVert\mathbf r_6\rVert=l_4\)（对 \(J_{\text{toe}}\)，\(l_4=0\)，故第 6 列为 \([0,\ 0]^T\)）。

$$
\textcolor{#16a34a}{\frac{\partial\mathbf{p}_{\text{tip}}}{\partial q_j}}
= \mathbf{e}_z \times \textcolor{#0284c7}{\mathbf{r}_j}
= R\!\left(\tfrac{\pi}{2}\right)\textcolor{#0284c7}{\big(\mathbf{p}_{\text{tip}}-\mathbf{p}_{c(j)}\big)}
= \textcolor{#16a34a}{\begin{bmatrix} -(y_{\text{tip}}-y_{c(j)}) \\ x_{\text{tip}}-x_{c(j)} \end{bmatrix}},
\qquad j = 3, 4, 5, 6
$$

---

## A.2 第二重物理意义：单位水平 / 竖直接触力分别在第 j 个广义力上的贡献

![图 A.4 第二重物理意义：转置矩阵与第 5 个广义力的标量加权展开](../assets/fig_a_0b_force_algebra_v2.svg)

将 \(\dot{\mathbf{p}}_{\text{tip}} = \sum_{j=1}^{6}\dot{q}_j\,\mathbf{c}_j\) 代入瞬时功率守恒 \(\mathbf{f}_c^T\dot{\mathbf{p}}_{\text{tip}} = \mathbf{Q}_c^T\dot{\mathbf{q}}\)，因各 \(\dot{q}_j\) 彼此独立，逐项比较系数即得：

$$
Q_{c,j} = \mathbf{c}_j^T \mathbf{f}_c = c_{j,x}\,f_x + c_{j,y}\,f_y,
\qquad
\mathbf{Q}_c = J_{\text{tip}}^T(\mathbf{q})\,\mathbf{f}_c
$$

因此，第 \(j\) 列的两个元素 \(c_{j,x},\,c_{j,y}\)，就是分别在足端施加单位水平力 \(\mathbf{f}_c = [1,\ 0]^T\) 与单位竖直力 \(\mathbf{f}_c = [0,\ 1]^T\) 时，在第 \(j\) 个广义力上的贡献：

- **第 1 列示例** \(\mathbf{c}_1 = [1,\ 0]^T\)（见下图 A.5）：施加单位水平接触力 \(\mathbf{f}_c = [1,\ 0]^T\ \text{N}\) 时，在机身水平平动坐标 \(q_1\) 上产生的广义力（水平分力）为 \(1\ \text{N}\)；施加单位竖直接触力 \(\mathbf{f}_c = [0,\ 1]^T\ \text{N}\) 时，在 \(q_1\) 上产生的广义力为 \(0\)。
- **第 5 列示例** \(\mathbf{c}_5 = [-r_{5,y},\ r_{5,x}]^T\)（见下图 A.6）：施加单位水平接触力 \(\mathbf{f}_c = [1,\ 0]^T\ \text{N}\) 时，对踝铰点 \(J_2\) 产生的力矩为 \(-r_{5,y}\ \text{N}\cdot\text{m}\)（竖直力臂）；施加单位竖直接触力 \(\mathbf{f}_c = [0,\ 1]^T\ \text{N}\) 时，对 \(J_2\) 产生的力矩为 \(+r_{5,x}\ \text{N}\cdot\text{m}\)（水平力臂）；若沿逆时针单位切线方向施加 \(1\ \text{N}\) 切向力，则产生最大力矩 \(\lVert\mathbf{r}_5\rVert\ \text{N}\cdot\text{m}\)。

### A.2.1 平动列（j = 1, 2）：沿世界轴的直接投影（平动分力，非力矩）

![图 A.5](../assets/fig_a_3_trans_force_v5.svg)

平动列 \(\mathbf{c}_1 = \mathbf{e}_x\)、\(\mathbf{c}_2 = \mathbf{e}_y\) 模长恒为 \(1\)，不涉及力臂放大，对应的广义力是**机身平动分力而非力矩**：

$$
Q_{c,1} = \mathbf{e}_x \cdot \mathbf{f}_c = f_x,
\qquad
Q_{c,2} = \mathbf{e}_y \cdot \mathbf{f}_c = f_y
$$

几何上，第 1、2 列分别把接触力 \(\mathbf{f}_c\) 正交投影到世界系 \(+X\) 与 \(+Y\) 轴，即单位接触力沿 \(+X/+Y\) 方向作用时直接等价为作用在机身平动坐标 \(q_1, q_2\) 上的水平 / 竖直分力。

### A.2.2 转动列（j = 3, 4, 5, 6）：单位接触力在对应铰点产生的力矩

![图 A.6](../assets/fig_a_3_rot_force_v6.svg)

转动列对应的广义力 \(Q_{c,j}\) 为**力矩**（力矩 = 力 × 力臂，**力臂**即转轴到力的作用线的垂直距离，逆时针为正；\(j=3\) 为机身俯仰力矩，\(j=4,5,6\) 为髋、踝、趾关节力矩）：

$$
Q_{c,j} = \mathbf{c}_j \cdot \mathbf{f}_c = \lVert\mathbf{r}_j\rVert\,(\mathbf{f}_c \cdot \hat{\mathbf{t}}_j) = (-r_{j,y})\,f_x + (r_{j,x})\,f_y = (\mathbf{r}_j \times \mathbf{f}_c)_z,
\qquad j = 3, 4, 5, 6
$$

- **看图 A.6 左（按杆臂 / 切线拆力）**：把接触力 \(\mathbf{f}_c\) 拆成两半——顺着杆臂指向转轴的**径向力** \(\mathbf{f}_\parallel\) 作用线穿过转轴，力臂为 \(0\)（类似顺着门板往门轴里推，推不动，力矩为 \(0\)）；垂直于杆臂的**切向力** \(f_\perp = \mathbf{f}_c\cdot\hat{\mathbf{t}}_j\)（沿 \(\mathbf{c}_j\) 的逆时针切线方向）垂直于杆臂，力臂就是整根杆臂长 \(\lVert\mathbf{r}_j\rVert\)（即 \(\lVert\mathbf{c}_j\rVert\)），所以力矩 = 切向力 × 杆臂长 = \(\lVert\mathbf{r}_j\rVert\,f_\perp\)。
- **看图 A.6 右（按水平 / 竖直拆力）**：水平力 \(f_x\) 的作用线是一条水平线，转轴到它的垂直距离就是竖直高度差 \(-r_{j,y}\)（即 \(c_{j,x}\)，单位水平力产生的力矩）；竖直力 \(f_y\) 的作用线是一条竖直线，转轴到它的垂直距离就是水平跨度 \(+r_{j,x}\)（即 \(c_{j,y}\)，单位竖直力产生的力矩）。6 个列向量的 \(x, y\) 分量横向拼成 \(J_{\text{tip}}\) 后，第 1、2 行自然成为 \(f_x, f_y\) 在 6 个坐标上的权重（双点接触中 \(J_{\text{toe}}\) 第 6 列为 \(\mathbf{0}\)，因趾关节接触力直接压在转轴 \(J_3\) 上、力臂为 \(0\)）。
