%% setup.m — 경로와 파라미터를 한 번에 올리고 모델을 연다
%  MATLAB 에서 저장소 최상위로 가서  >> setup
%  그다음 WSL 에서 bash run_all.sh, 마지막으로 Simulink 에서 Run (README 3장)
%
%  하는 일
%    1. simulink/ 를 경로에 넣는다 (TP_gcs.m · haeyang_points*.m · gcs_init.m)
%    2. simulink/AVSCD2_dev_setup.m 을 돌린다 — 웨이포인트 표 · 제어 이득 · ROS_DOMAIN_ID
%    3. simulink/AVSCD2_missions_dev.slx 를 연다
%  모델의 InitFcn 도 같은 셋업을 부르므로, setup 없이 모델만 열어 Run 해도 돈다.

repo_root = fileparts(mfilename('fullpath'));
addpath(fullfile(repo_root, 'simulink'));
run(fullfile(repo_root, 'simulink', 'AVSCD2_dev_setup.m'));
open_system(fullfile(repo_root, 'simulink', 'AVSCD2_missions_dev.slx'));
fprintf('[setup] 모델을 열었다. WSL 에서 bash run_all.sh 를 띄운 뒤 Run\n');
