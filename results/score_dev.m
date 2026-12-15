function score_dev(matFile, outTxt)
% 텀프로젝트 요구조건 4장 채점표 항목을 주행 기록으로 잰다
D = load(matFile); L = D.L; S = D.S;
fid = fopen(outTxt, 'w', 'n', 'UTF-8'); c = onCleanup(@() fclose(fid));
pr = @(varargin) fprintf(fid, varargin{:});
pr('S fields: %s\n', strjoin(fieldnames(S)', ' '));
t = S.t(:); N = S.x_n(:); E = S.y_n(:); psi = S.psi(:); u = S.u(:); v = S.v(:);
md = interp1(L.mode.t, double(L.mode.v), t, 'previous', 1);
dn = interp1(L.dest_num.t, double(L.dest_num.v), t, 'previous', 1);
ph = interp1(L.dk_phase.t, double(L.dk_phase.v), t, 'previous', 0);
spd = hypot(u, v);
Lh = 4.9; B = 2.46;
% 선체 윤곽 점 (몸체 좌표: 앞 x, 오른 y)
s = linspace(-0.5, 0.5, 11)';
hull = [Lh*s, -B/2*ones(11,1); Lh*s, B/2*ones(11,1); Lh/2*ones(11,1), B*s; -Lh/2*ones(11,1), B*s];
hullNE = @(k) [N(k) + hull(:,1)*cos(psi(k)) - hull(:,2)*sin(psi(k)), E(k) + hull(:,1)*sin(psi(k)) + hull(:,2)*cos(psi(k))];

%% A1 게이트
gN = [-26 -20.5 -15 -9.5 -4 1.5]; gR = [4.5 6.6 6.6 4.0 1.4 1.9]; gG = [-4.5 -1.4 -1.4 -4.0 -6.6 -7.1];
pr('\n[A1] 게이트 (부표 반지름 0.75 m)\n'); a1 = 0; last = 0;
for g = 1:6
    k = find(N(1:end-1) < gN(g) & N(2:end) >= gN(g), 1);
    if isempty(k), pr('  gate%d 안 지남\n', g); continue; end
    e = E(k); ok = e > gG(g) + 0.75 && e < gR(g) - 0.75 && k > last;
    % 선체가 부표에 닿았나
    dmin = inf;
    for kk = max(1,k-60):min(numel(t),k+60)
        P = hullNE(kk);
        dmin = min([dmin; hypot(P(:,1)-gN(g), P(:,2)-gR(g)) - 0.75; hypot(P(:,1)-gN(g), P(:,2)-gG(g)) - 0.75]);
    end
    pr('  gate%d t=%.1f 동 %.2f (중심 %.2f) 순서 %d, 선체-부표 최소 %.2f m -> %s\n', g, t(k), e, (gR(g)+gG(g))/2, k > last, dmin, string(ok && dmin > 0));
    a1 = a1 + (ok && dmin > 0); last = k;
end
pr('  A1 = %d / 6\n', a1);

%% A2 A3 위치유지
W = [10 0; -14 -20]; nm = {'WP1', 'WP2'}; A23 = [0 0];
pr('\n[A2/A3] 위치유지 (5 m · 0.1 m/s · 5 s)\n');
for w = 1:2
    r = hypot(N - W(w,1), E - W(w,2)); in = r <= 5; st = in & spd <= 0.1;
    run = 0; best = 0;
    for k = 1:numel(t), if st(k), run = run + 0.05; best = max(best, run); else, run = 0; end, end
    ki = find(in);
    if isempty(ki), pr('  %s 링 진입 없음\n', nm{w}); continue; end
    pr('  %s 링 안 %.1f s (t %.1f~%.1f), 최소거리 %.2f m, 링 안 최저속력 %.3f m/s, 정지 연속 최대 %.2f s\n', ...
        nm{w}, numel(ki)*0.05, t(ki(1)), t(ki(end)), min(r), min(spd(in)), best);
    A23(w) = 2 + 2*(best >= 5);
end
pr('  A2 = %d / 4, A3 = %d / 4\n', A23);

%% A4 B3 도킹
pr('\n[A4/B3] 도킹\n');
b = L.bay.v; if size(b,1) == 2 && size(b,2) ~= 2, b = b.'; end
pr('  카메라 베이 끝값 동 %.1f (지정 표식 red triangle = 동 +8.6)\n', b(end,2));
i3 = find(md == 3);
k = i3(end); P = hullNE(k);
inBay = all(P(:,1) > 22.5 & P(:,1) < 29.5 & P(:,2) > 4.6 & P(:,2) < 12.6);
pr('  도킹 끝 t=%.1f 북 %.2f 동 %.2f 선수 %.1f deg, 선체 전체가 베이 안 %d, 속력 %.3f\n', t(k), N(k), E(k), rad2deg(psi(k)), inBay, spd(k));
% 베이 벽 (가로 0.6 m): 동 ±4.3 ±12.9 의 세로벽 북 22.5~29.8, 뒷벽 북 29.8
walls = [-12.9 -4.3 4.3 12.9];
dw = inf; kw = 0;
for kk = 1:numel(t)
    if N(kk) < 15 || abs(E(kk)) > 20, continue; end
    P = hullNE(kk);
    for x = walls
        seg = P(:,1) > 22.5; if ~any(seg), continue; end
        d = min(abs(P(seg,2) - x)) - 0.3; if d < dw, dw = d; kw = kk; end
    end
    d = min(29.5 - P(:,1)); if d < dw, dw = d; kw = kk; end
end
pr('  선체-도크 벽 최소 여유 %.2f m (t=%.1f)\n', dw, t(kw));
side = md == 3 & ph == 2;
if any(side)
    pd = deg2rad(90);
    he = rad2deg(abs(atan2(sin(psi(side) - pd), cos(psi(side) - pd))));
    vv = abs(v(side)) > 0.3; run = 0; best = 0;
    for q = vv', if q, run = run + 0.05; best = max(best, run); else, run = 0; end, end
    pr('  옆걸음(phase 2) %.1f s: 자세오차 최대 %.1f deg, 최대|u| %.2f m/s, |v|>0.3 연속 최대 %.1f s\n', sum(side)*0.05, max(he), max(abs(u(side))), best);
end
for p = 0:3, q = md == 3 & ph == p; if any(q), pr('  phase %d: %.1f s, 자세오차 최대 %.1f, 최대|u| %.2f, 최대|v| %.2f\n', p, sum(q)*0.05, max(rad2deg(abs(atan2(sin(psi(q)-pi/2), cos(psi(q)-pi/2))))), max(abs(u(q))), max(abs(v(q)))); end, end

%% A5 탐색
pr('\n[A5] 탐색 (빨강·초록 시계 / 노랑 반시계)\n');
dirs = {'시계', '반시계'}; C = [28 -31; 23 -57; 7 -42]; cn = {'red', 'green', 'yellow'}; want = [1 1 -1]; a5 = 0; ok3 = 0;
for i = 1:3
    q = md == 2 & hypot(N - C(i,1), E - C(i,2)) < 20;
    if ~any(q), pr('  %s 로이터 없음\n', cn{i}); continue; end
    th = unwrap(atan2(E(q) - C(i,2), N(q) - C(i,1)));   % 북에서 동쪽으로 잰 방위 — 늘면 시계
    tot = th(end) - th(1);
    dmin = min(hypot(N(q) - C(i,1), E(q) - C(i,2)));
    turn = abs(tot) >= 2*pi - 0.2; dirok = sign(tot) == want(i);
    pr('  %s: 누적 %.0f deg (%s), 중심 최소거리 %.1f m -> 회전 %d 방향 %d\n', cn{i}, rad2deg(tot), dirs{1 + (tot <= 0)}, dmin, turn, dirok);
    a5 = a5 + 2*turn + (turn && dirok); ok3 = ok3 + (turn && dirok);
end
pr('  A5 = %d / 9, B2 = %d / 4\n', a5, 4*(ok3 == 3));

%% A6 장애물 · 경계
pr('\n[A6] 장애물 (선체 윤곽 기준)\n');
dome = [-12 -34.5; -42 -43.5; -12 -52.5; -42 -61.5; -26 -32.3; -40 -32.3; -44.8 -48; -10.2 -57; -14 -66];
pil = [-8.6 -38; -45.4 -57; -8.6 -66];
bar = [-33.5 -34.5 1.59174; -20.5 -43.5 1.54636; -33.5 -52.5 1.59872; -20.5 -61.5 1.54985];  % 북 동 yaw(ENU)
zone = find(E < -28 & E > -72 & N < -6 & N > -48 & t > 300);
dmin = inf; what = '';
for kk = zone'
    P = hullNE(kk);
    for j = 1:size(dome,1), d = min(hypot(P(:,1)-dome(j,1), P(:,2)-dome(j,2))) - 0.9; if d < dmin, dmin = d; what = sprintf('dome%d t=%.1f', j, t(kk)); end, end
    for j = 1:size(pil,1), d = min(hypot(P(:,1)-pil(j,1), P(:,2)-pil(j,2))) - 0.7; if d < dmin, dmin = d; what = sprintf('pillar%d t=%.1f', j, t(kk)); end, end
    for j = 1:4
        a = bar(j,3);   % ENU yaw: 축 방향 (동 cos a, 북 sin a)
        de = P(:,2) - bar(j,2); dnn = P(:,1) - bar(j,1);
        al = de*cos(a) + dnn*sin(a); cr = -de*sin(a) + dnn*cos(a);
        dx = max(abs(al) - 11, 0); dy = max(abs(cr) - 0.45, 0);
        d = min(hypot(dx, dy)); if d < dmin, dmin = d; what = sprintf('barrier%d t=%.1f', j, t(kk)); end
    end
end
pr('  선체-장애물 최소 여유 %.2f m (%s) -> 접촉 %d\n', dmin, what, dmin <= 0);
% 경계: 동 -70~-30 안에 있는 동안 북 -46~-8
k0 = find(E(1:end-1) > -30 & E(2:end) <= -30 & N(1:end-1) < -8 & N(1:end-1) > -22, 1);
k1 = find(E(1:end-1) > -70 & E(2:end) <= -70, 1); if isempty(k1), k1 = numel(t); end
pr('  장애물 구간 진입 t=%.1f (북 %.2f) ~ 종료 t=%.1f, 걸린 시간 %.1f s\n', t(k0), N(k0), t(k1), t(k1)-t(k0));
inside = false(size(t)); inside(k0:k1) = true; inside = inside & E < -30 & E > -70;
outN = inside & (N > -8 | N < -46);
% 선체 윤곽까지
worst = inf;
for kk = find(inside)'
    P = hullNE(kk); worst = min([worst; P(:,1) + 46; -8 - P(:,1)]);
end
pr('  경계 구역 안 중심 이탈 %d 샘플, 선체 윤곽-경계 최소 여유 %.2f m\n', sum(outN), worst);

%% 종료 게이트
k = find(E(1:end-1) > -70 & E(2:end) <= -70, 1);
if isempty(k), pr('\n[종료게이트] 동 -70 을 안 넘음. 마지막 동 %.2f 북 %.2f\n', E(end), N(end));
else, pr('\n[종료게이트] t=%.1f 북 %.2f (빨강 -34 · 초록 -44 사이?) %d\n', t(k), N(k), N(k) < -34.75 && N(k) > -43.25); end

%% 추진기
pr('\n[C3] 추진기 최대 |F|: ');
for f = {'FL','FR','FB'}, if isfield(S, f{1}), pr('%s %.0f N  ', f{1}, max(abs(S.(f{1})))); end, end
pr('\n');
end
