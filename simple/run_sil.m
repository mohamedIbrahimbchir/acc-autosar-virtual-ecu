function T = run_sil()
% RUN_SIL  Test SIL back-to-back : MIL (Model Reference en Normal) contre SIL (code C
% AUTOSAR généré et compilé, exécuté dans le banc ACC_MIL) sur les scénarios S1-S4.
%   Le mode SIL des 3 Model Reference est imposé par Simulink.SimulationInput
%   (setBlockParameter) : rien n'est sauvegardé, ACC_MIL.slx et les 3 SWC restent inchangés.
%   Signaux comparés : AccelRequest, AccState, EngineTorqueReq, BrakeDecelReq.
%   Critère : écart absolu maximal <= 1e-6 sur chaque signal et chaque scénario.
%   Sortie : simple/results/sil/sil_summary.csv
% Usage (dans simple/) : run_sil

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
out_dir = fullfile(here, 'results', 'sil');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

TOL = 1e-6;
mdl = 'ACC_MIL';
swcs = {'RadarProc_SWC', 'AccCtrl_SWC', 'LongCmd_SWC'};
sigs = {'AccelRequest', 'AccState', 'EngineTorqueReq', 'BrakeDecelReq'};
load_system(fullfile(here, [mdl '.slx']));

S = test_scenarios();
rows = {};
for i = 1:numel(S)
  s = S(i);
  base = Simulink.SimulationInput(mdl);
  base = base.setVariable('scn', s.scn).setVariable('v0', s.v0).setVariable('vl0', s.vl0) ...
             .setVariable('d0', s.d0).setVariable('T_end', s.T);
  sil = base;
  for k = 1:numel(swcs)
    base = base.setBlockParameter([mdl '/' swcs{k}], 'SimulationMode', 'Normal');
    sil  = sil.setBlockParameter([mdl '/' swcs{k}], 'SimulationMode', 'Software-in-the-loop (SIL)');
  end
  fprintf('run_sil: %s MIL ...\n', s.id);
  o_mil = sim(base);
  fprintf('run_sil: %s SIL ...\n', s.id);
  o_sil = sim(sil);
  for k = 1:numel(sigs)
    a = o_mil.logsout.get(sigs{k}).Values;
    c = o_sil.logsout.get(sigs{k}).Values;
    if numel(a.Time) ~= numel(c.Time) || any(abs(a.Time - c.Time) > 1e-9)
      d = Inf;  note = 'time vectors differ';
    else
      d = max(abs(double(squeeze(a.Data)) - double(squeeze(c.Data))));  note = '';
    end
    ok = d <= TOL;
    rows(end + 1, :) = {s.id, sigs{k}, numel(a.Time), d, pf(ok), note}; %#ok<AGROW>
  end
end
close_system(mdl, 0);    % sans sauvegarde

T = cell2table(rows, 'VariableNames', {'scenario', 'signal', 'samples', 'max_abs_diff', 'result', 'note'});
writetable(T, fullfile(out_dir, 'sil_summary.csv'));
fprintf('\n%-4s %-16s %8s %14s  %s\n', 'scen', 'signal', 'samples', 'max |diff|', 'result');
for r = 1:height(T)
  fprintf('%-4s %-16s %8d %14.3g  %s %s\n', T.scenario{r}, T.signal{r}, T.samples(r), ...
    T.max_abs_diff(r), T.result{r}, T.note{r});
end
fprintf('run_sil: %d / %d PASS (tolerance %g)\n', sum(strcmp(T.result, 'PASS')), height(T), TOL);
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
