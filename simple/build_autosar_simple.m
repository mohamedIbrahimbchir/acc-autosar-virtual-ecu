function build_autosar_simple()
% BUILD_AUTOSAR_SIMPLE  Génération de code AUTOSAR Classic (Embedded Coder, autosar.tlc) pour
% les 3 SWC : code C, ARXML et rapport HTML avec traçabilité modèle <-> code.
% Sorties : simple/results/<SWC>/ (*.c, *.h, *.arxml, html/index.html).
% Génération de code seule (pas de compilation). Usage (dans simple/) : build_autosar_simple

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);

models = {'RadarProc_SWC', 'AccCtrl_SWC', 'LongCmd_SWC'};
% 1) contrôle : aucun bloc à temps continu dans les SWC (sinon arrêt avec la liste)
bad = {};
for k = 1:numel(models)
  mdl = models{k};
  load_system(fullfile(here, [mdl '.slx']));
  fprintf('build_autosar_simple: %s solver %s, step %s\n', mdl, get_param(mdl, 'Solver'), ...
    get_param(mdl, 'FixedStep'));
  bad = [bad; continuous_blocks(mdl)]; %#ok<AGROW>
end
if ~isempty(bad)
  fprintf('build_autosar_simple: continuous sample time in:\n');
  fprintf('  %s\n', bad{:});
  error('build_autosar_simple:continuous', '%d block(s) with continuous sample time', numel(bad));
end
fprintf('build_autosar_simple: no continuous sample time in the 3 SWCs\n');

% 2) génération de code
for k = 1:numel(models)
  mdl = models{k};
  slbuild(mdl);
  src = fullfile(b, [mdl '_autosar_rtw']);
  dst = fullfile(here, 'results', mdl);
  if exist(dst, 'dir'), rmdir(dst, 's'); end
  mkdir(dst);
  for pat = {'*.c', '*.h', '*.arxml'}
    f = dir(fullfile(src, pat{1}));
    for i = 1:numel(f)
      copyfile(fullfile(src, f(i).name), dst);
    end
  end
  copyfile(fullfile(src, 'html'), fullfile(dst, 'html'));
  close_system(mdl, 0);
  fprintf('build_autosar_simple: %s -> %s\n', mdl, dst);
end
end

function bad = continuous_blocks(mdl)
% Blocs dont le temps d'échantillonnage compilé est continu ([0 0]) ou "fixed in minor
% step" ([0 1]).
bad = {};
feval(mdl, [], [], [], 'compile');
c = onCleanup(@() feval(mdl, [], [], [], 'term'));
blks = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'block');
for i = 1:numel(blks)
  ts = get_param(blks{i}, 'CompiledSampleTime');
  if ~iscell(ts), ts = {ts}; end
  for j = 1:numel(ts)
    if numel(ts{j}) == 2 && ts{j}(1) == 0 && ~isinf(ts{j}(2))
      bad{end + 1, 1} = sprintf('%s  [%g %g]', blks{i}, ts{j}); %#ok<AGROW>
      break
    end
  end
end
end
