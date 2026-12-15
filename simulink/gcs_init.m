function gcs_init(mdl, setupName)
%GCS_INIT  모델 InitFcn — Run 을 누르면 블록 파라미터를 읽기 전에 먼저 돈다
%
%   1. 경로   이 폴더를 경로 맨 앞에 넣는다 (TP_gcs.m · haeyang_points.m 이 여기 것으로 잡힌다)
%   2. 셋업   베이스 워크스페이스에 TR 이 없으면 셋업 스크립트를 돌린다
%             (있으면 건드리지 않는다 — 손으로 바꾼 값을 지우지 않게)
%   3. GCS    TP_gcs 창을 첫 스텝 전에 세운다. gcs_on = 0 이면 창을 안 띄운다
%
%   모델의 GCS 블록이 매 제어 주기 TP_gcs(v, t) 를 부른다 (coder.extrinsic).
%   창을 첫 스텝 안에서 만들면 지도 타일을 받는 몇 초 동안 모델이 멎는다 —
%   그 사이 가제보는 마지막 추력을 쥔 채 배를 민다. 그래서 여기서 미리 세운다.

mdl  = char(mdl);
here = fileparts(mfilename('fullpath'));
addpath(here);

if nargin >= 2 && evalin('base', 'exist(''TR'', ''var'')') ~= 1
    fprintf('[%s] 베이스에 TR 이 없어 %s 를 먼저 돌린다\n', mdl, setupName);
    evalin('base', sprintf('run(''%s'');', strrep(fullfile(here, [setupName '.m']), '''', '''''')));
end

on = true;
if evalin('base', 'exist(''gcs_on'', ''var'')') == 1
    on = logical(evalin('base', 'gcs_on'));
end
setappdata(0, 'TP_gcs_model', mdl);
setappdata(0, 'TP_gcs_on', on);
if isappdata(0, 'TP_state'), rmappdata(0, 'TP_state'); end
if on
    TP_gcs('init', mdl);
    fprintf('[%s] GCS 창 준비 완료 (TP_gcs.m: %s)\n', mdl, which('TP_gcs'));
end
end
