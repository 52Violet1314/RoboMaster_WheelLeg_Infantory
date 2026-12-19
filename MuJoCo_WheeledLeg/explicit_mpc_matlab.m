%% 显式 MPC 生成器（教学版，MATLAB）
% 对应论文 docs/explicit_mpc/paper.html 第 4、5 章：
%   五个刚体方程 -> A/B -> H -> 81 区域 -> 16 个 T_FA
% 最后用独立的投影梯度 QP 交叉验证「查表 = 最优」。
%
% 用法（在 MuJoCo_WheeledLeg 目录下）：
%   matlab -batch "run('explicit_mpc_matlab.m')"
% 依赖：基础 MATLAB 即可（expm + 线性代数），不需要任何工具箱。

clear; clc; format compact;

%% ---------------- 0. 参数（与 generate_mpc.py 的 BODY 一致） ----------------
p = struct('R_w',0.060, 'R_l',0.222, 'l_c',0.0024, ...
           'm_w',0.512, 'm_l',1.056, 'm_b',16.862, ...
           'I_z',0.189, 'I_b',0.3129, 'g',9.81);

L    = 0.150;      % 腿长 [m]
Ts   = 1e-3;       % 采样周期 [s]
Nh   = 3;          % 预测步数
Q    = diag([20 1 4000 1 35000 10 35000 10 40000 1]);
R    = diag([10 10 1 1]);
lim  = [7 7 10 10]';   % 四路输入上限 [N*m]

%% ---------------- 1. 五个刚体方程 -> M, Nm, Pm ----------------
[M, Nm, Pm] = build_mnp(p, L);
fprintf('M 条件数 = %.2f  (Python: 34.7)\n', cond(M));

%% ---------------- 2. 线性化：qdd = -M^-1 (Nm*theta + Pm*u) ----------------
G  = -M \ Nm;        % 5x3  d(qdd)/d(theta)
Hg = -M \ Pm;        % 5x4  d(qdd)/du

A = zeros(10);  B = zeros(10,4);
for r = 1:2:9                      % 0-based 的 0,2,4,6,8 行 = 纯积分器
    A(r, r+1) = 1;
end
for j = 1:3                        % theta_ll / theta_lr / theta_b
    col = 2*j + 3;                 % 1-based 第 5 / 7 / 9 列
    A(2,  col) = p.R_w*(G(1,j) + G(2,j))/2;
    A(4,  col) = (p.R_w*(-G(1,j) + G(2,j)) - L*G(3,j) + L*G(4,j))/(2*p.R_l);
    A(6,  col) = G(3,j);
    A(8,  col) = G(4,j);
    A(10, col) = G(5,j);
end
for h = 1:4
    B(2,  h) = p.R_w*(Hg(1,h) + Hg(2,h))/2;
    B(4,  h) = (p.R_w*(-Hg(1,h) + Hg(2,h)) - L*Hg(3,h) + L*Hg(4,h))/(2*p.R_l);
    B(6,  h) = Hg(3,h);
    B(8,  h) = Hg(4,h);
    B(10, h) = Hg(5,h);
end

fprintf('自检 A(2,5) = %9.4f   (Python: -39.7735)\n', A(2,5));
fprintf('自检 B(2,1) = %9.4f   (Python:  10.4189)\n', B(2,1));
fprintf('开环极点：'); disp(eig(A).');

%% ---------------- 3. 零阶保持离散化 ----------------
Z  = expm([A B; zeros(4,14)]*Ts);
Ad = Z(1:10, 1:10);
Bd = Z(1:10, 11:14);
fprintf('自检 max|Bd| = %.4f  (Python: 0.1190)\n', max(abs(Bd(:))));

%% ---------------- 4. 终端代价 P：离散 Riccati 迭代 ----------------
Pare = dare_iter(Ad, Bd, Q, R);

%% ---------------- 5. 凝聚：H, F, K ----------------
H = Nh*R;  F = zeros(4,10);
ax = eye(10);  bu = zeros(10,4);
for k = 1:Nh
    ax = Ad*ax;
    bu = Ad*bu + Bd;
    if k == Nh, W = Pare; else, W = Q; end
    H = H + bu'*W*bu;
    F = F + bu'*W*ax;
end
K = H \ F;
fprintf('自检 H(1,1) = %8.4f   (Python: 43.7337)\n', H(1,1));
fprintf('自检 K(1,1) = %8.4f   (Python: -0.5134)\n', K(1,1));
fprintf('H 条件数 = %.2f，特征值：%s\n', cond(H), mat2str(eig(H).', 4));

%% ---------------- 6. 81 个区域 + 16 个 T_FA ----------------
[regions, masks, Tcube] = region_table(H);
fprintf('区域数 = %d，自由集掩码 = %d 个\n', size(regions,1), numel(unique(masks)));
fprintf('mask=14 的 T_FA（髋左那行应为 0.805）：\n');
disp(Tcube(3, 1, 15));

%% ---------------- 7. 交叉验证：查表 vs 投影梯度 QP ----------------
x0 = [0; 0.304; 0.151; 0; 0.079; 0; 0.079; 0; 0.142; 0];
v  = -K*x0;
[u_exp, r] = eval_region(H, regions, masks, Tcube, v, lim);
fprintf('算例：区域 #%d，status = %s\n', r-1, mat2str(regions(r,:)));
fprintf('v  = [%s]\n', num2str(v.', 4));
fprintf('u* = [%s]   (Python: 7.0000 6.0182 6.5353 1.1788)\n', num2str(u_exp.', 4));
fprintf('与 QP 的差 = %.2e\n', max(abs(u_exp - qp_pg(H, v, lim))));

rng(7);  worst = 0;  nbad = 0;
for t = 1:500
    x = [0.2*(rand-0.5); 3*(rand-0.5); 0.6*(rand-0.5); 1.4*(rand-0.5); ...
         0.2*(rand-0.5); 1.4*(rand-0.5); 0.2*(rand-0.5); 1.4*(rand-0.5); ...
         0.3*(rand-0.5); 1.8*(rand-0.5)];
    v = -K*x;
    u1 = eval_region(H, regions, masks, Tcube, v, lim);
    d  = max(abs(u1 - qp_pg(H, v, lim)));
    worst = max(worst, d);
    if d > 1e-3, nbad = nbad + 1; end
end
fprintf('500 个随机状态：最大差异 %.2e N*m，超差 %d 个\n', worst, nbad);

%% ---------------- 8. 保存 ----------------
save('explicit_mpc_matlab.mat', 'A','B','Ad','Bd','H','F','K', ...
     'regions','masks','Tcube','lim','L','Ts','Nh','Q','R');
fprintf('已保存 explicit_mpc_matlab.mat\n');

%% ======================================================================
%%                              局部函数
%% ======================================================================
function [M, Nm, Pm] = build_mnp(p, L)
% 论文式 (2.1)-(2.5) 的 M / N / P（与 lqr_k.py::build_MNP 逐项一致）
Rw = p.R_w; Rl = p.R_l; lc = p.l_c;
mw = p.m_w; ml = p.m_l; mb = p.m_b;
Ib = p.I_b; Iz = p.I_z; g = p.g;
Iw = 0.5*mw*Rw^2;
Il = ml*(L^2 + 0.048^2)/12;
lw = L/2; lb = L/2;

A1  = Iw*L/Rw + mw*Rw*L + ml*Rw*lb;
B1  = ml*lw*lb - Il;
C1  = (ml*lw + mb*L/2)*g;
D1  = 1 + L/Rw;
k3  = mw*Rw^2 + Iw + ml*Rw^2 + 0.5*mb*Rw^2;
k3p = ml*Rw*lw + mb*Rw*L/2;
k4  = mw*Rw*lc + Iw*lc/Rw + ml*Rw*lc;
k4p = ml*lw*lc;
k5  = Iz*Rw/(2*Rl) + Iw*Rl/Rw;
k5p = Iz*L/(2*Rl);

M = zeros(5);  Nm = zeros(5,3);  Pm = zeros(5,4);
M(1,1)=A1; M(1,3)=B1;  Nm(1,1)=C1;  Pm(1,1)=-D1; Pm(1,3)=1;      % 左腿
M(2,2)=A1; M(2,4)=B1;  Nm(2,2)=C1;  Pm(2,2)=-D1; Pm(2,4)=1;      % 右腿
M(3,1:4) = [-k3 -k3 -k3p -k3p];       Pm(3,1:2) = [1 1];          % 水平
M(4,1:4) = [k4 k4 k4p k4p]; M(4,5) = -Ib;                         % 俯仰
Nm(4,3) = mb*g*lc;
Pm(4,1:2) = [-lc/Rw -lc/Rw];  Pm(4,3:4) = [-1 -1];
M(5,1:4) = [k5 -k5 k5p -k5p];                                     % 偏航
Pm(5,1) = -Rl/Rw;  Pm(5,2) = Rl/Rw;
end

function P = dare_iter(A, B, Q, R)
% 离散 Riccati 值迭代，不需要工具箱
P = Q;
for it = 1:50000
    Pn = Q + A'*P*A - A'*P*B/(R + B'*P*B)*B'*P*A;
    if norm(Pn - P, inf) <= 1e-13*max(1, norm(Pn, inf))
        P = Pn; break;
    end
    P = Pn;
end
end

function [regions, masks, Tcube] = region_table(H)
% 3^4 枚举；每个自由集预解一次 T_FA = -H_FF^-1 H_FA
vals = [0 -1 1];
[g4, g3, g2, g1] = ndgrid(vals);       % g1 变化最快，与 itertools.product 同序
P81  = [g1(:) g2(:) g3(:) g4(:)];      % 81x4，元素属于 {0,+1,-1}
cnt  = sum(P81 ~= 0, 2);
[~, ord] = sortrows([cnt, (1:81)']);   % 稳定排序：0 饱和 -> 1 路 -> 2 路 ...
regions = P81(ord, :);

masks  = zeros(81,1);
Tcube  = zeros(4,4,16);
done   = false(1,16);
for r = 1:81
    sig  = regions(r,:);
    free = find(sig == 0);
    act  = find(sig ~= 0);
    mk   = sum(2.^(free - 1)) + 1;     % mask 0..15 -> 索引 1..16
    masks(r) = mk - 1;
    if ~done(mk)
        T = zeros(4);
        if ~isempty(free) && ~isempty(act)
            T(free, act) = -H(free,free) \ H(free,act);
        end
        Tcube(:,:,mk) = T;
        done(mk) = true;
    end
end
end

function [u, r] = eval_region(H, regions, masks, Tcube, v, lim)
% 顺序扫描 81 个区域，返回第一个通过 KKT 的（与 C 版 evaluate 等价）
u = zeros(4,1);
for r = 1:81
    sig = regions(r,:)';
    act = sig ~= 0;
    delta = zeros(4,1);
    delta(act) = sig(act).*lim(act) - v(act);
    uu = v + Tcube(:,:,masks(r)+1)*delta;
    uu(act) = sig(act).*lim(act);
    if any(abs(uu) > lim + 2e-5), continue; end
    g   = H*(uu - v);
    tol = 2e-5*(1 + max(abs(H)*abs(uu - v)));
    if all(sig.*g <= tol)
        u = uu; return;
    end
end
r = 0;
end

function u = qp_pg(H, v, lim)
% 投影梯度求解 min 1/2 (u-v)'H(u-v) s.t. |u|<=lim，作为独立参照
alpha = 1/max(eig(H));
u = min(max(v, -lim), lim);
for it = 1:20000
    un = min(max(u - alpha*(H*(u - v)), -lim), lim);
    if norm(un - u, inf) < 1e-12, u = un; break; end
    u = un;
end
end
