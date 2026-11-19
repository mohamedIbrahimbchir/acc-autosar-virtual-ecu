function build_autosar(models)
% BUILD_AUTOSAR  Stage 13 core: AUTOSAR Classic code generation for the ACC v2 and AEB
% controllers (code generation only, no compilation).
%
%   build_autosar()                       % both models
%   build_autosar({'aeb_controller'})     % one model
%
% For each model, in memory only (the .slx files are NOT saved, so the validated MIL
% models stay unchanged):
%   - root inports set to scalar double (explicit types for the AUTOSAR data elements),
%   - System Target File autosar.tlc (AUTOSAR Classic), code generation only,
%   - autosar.api.create(mdl, 'default'): default SWC mapping, one sender-receiver port
%     per root inport/outport, one periodic runnable at the model step (0.02 s = 20 ms),
%   - HTML code generation report with model-to-code and code-to-model traceability.
% Build folder: <project>/codegen (git-ignored). Outputs copied to
% results/autosar/<model>/ : *.c, *.h, *.arxml and html/ (open
% html/index.html).
%
% The controllers have no fault-injection input yet (DEV-FI-01 is a phase-2 design item
% of Stage 11c), so nothing has to be tied to constant 0 for this build.

if nargin < 1
  models = {'acc_controller_v2', 'aeb_controller'};
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'));
cg = fullfile(root, 'codegen');
if ~exist(cg, 'dir'), mkdir(cg); end
old = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cg, 'CodeGenFolder', cg, 'createDir', true);
cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', old));

for k = 1:numel(models)
  mdl = models{k};
  fprintf('build_autosar: %s\n', mdl);
  load_system(fullfile(root, 'simulink', [mdl '.slx']));

  % explicit scalar double root inports (the MIL harnesses feed doubles)
  ip = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Inport');
  for i = 1:numel(ip)
    set_param(ip{i}, 'OutDataTypeStr', 'double', 'PortDimensions', '1');
  end

  set_param(mdl, 'SystemTargetFile', 'autosar.tlc');
  set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.02', 'EnableMultiTasking', 'off');
  set_param(mdl, 'GenCodeOnly', 'on', ...
    'GenerateReport', 'on', 'LaunchReport', 'off', ...
    'IncludeHyperlinkInReport', 'on', ...           % code-to-model links
    'GenerateTraceInfo', 'on', ...                  % model-to-code navigation
    'GenerateTraceReport', 'on', 'GenerateTraceReportSl', 'on', ...
    'GenerateTraceReportSf', 'on', 'GenerateTraceReportEml', 'on', ...
    'GenerateCodeMetricsReport', 'on');

  autosar.api.create(mdl, 'default');
  ar = autosar.api.getAUTOSARProperties(mdl);
  swc = ar.get('XmlOptions', 'ComponentQualifiedName');
  sm = autosar.api.getSimulinkMapping(mdl);
  [rn, ~] = sm.getFunction('Periodic');
  fprintf('build_autosar: %s -> SWC %s, periodic runnable %s\n', mdl, swc, rn);

  slbuild(mdl);

  src = fullfile(cg, [mdl '_autosar_rtw']);
  dst = fullfile(root, 'results', 'autosar', mdl);
  if exist(dst, 'dir'), rmdir(dst, 's'); end
  mkdir(dst);
  for pat = {'*.c', '*.h', '*.arxml'}
    f = dir(fullfile(src, pat{1}));
    for i = 1:numel(f)
      copyfile(fullfile(src, f(i).name), dst);
    end
  end
  copyfile(fullfile(src, 'html'), fullfile(dst, 'html'));
  fprintf('build_autosar: %s outputs in %s\n', mdl, dst);
  close_system(mdl, 0);      % do not save: the MIL model stays unchanged
end
fprintf('build_autosar: done\n');
end
