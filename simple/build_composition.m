function build_composition(mode)
% BUILD_COMPOSITION  Modèle d'architecture AUTOSAR ACC_Composition.slx : 3 composants liés aux
% modèles RadarProc_SWC, AccCtrl_SWC, LongCmd_SWC, connectés ; export de l'ARXML de la
% composition dans simple/results/ACC_Composition/.
% Usage (dans simple/) : build_composition         (tout : modèle, ARXML, image)
%                        build_composition('png')  (image seule, modèle existant)
if nargin < 1, mode = 'all'; end

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
old = cd(here);
c = onCleanup(@() cd(old));

name = 'ACC_Composition';
if bdIsLoaded(name), close_system(name, 0); end
% linkToModel convertit les ports des SWC en ports "bus element" et sauvegarde les modèles :
% les 3 SWC sont copiés avant et restaurés après l'export (ports simples nommés inchangés
% sur disque ; mêmes noms de ports, interfaces et éléments de données).
swcs = {'RadarProc_SWC', 'AccCtrl_SWC', 'LongCmd_SWC'};
bak = fullfile(b, 'swc_backup');
if ~exist(bak, 'dir'), mkdir(bak); end
for i = 1:numel(swcs)
  if bdIsLoaded(swcs{i}), close_system(swcs{i}, 0); end
  copyfile(fullfile(here, [swcs{i} '.slx']), bak);
end
restore = onCleanup(@() restore_swcs(here, bak, swcs)); %#ok<NASGU>
png = fullfile(here, 'results', [name '.png']);
if strcmp(mode, 'png')
  load_system(fullfile(here, [name '.slx']));
  widen_components(name);
  save_system(name);
  print(['-s' name], '-dpng', '-r150', png);
  close_system(name, 0);
  fprintf('build_composition: diagram results/%s.png regenerated\n', name);
  return
end
if exist(fullfile(here, [name '.slx']), 'file'), delete(fullfile(here, [name '.slx'])); end
arch = autosar.arch.createModel(name, false);   % false : ne pas ouvrir la fenêtre

comp = addComponent(arch, {'RadarProc', 'AccCtrl', 'LongCmd'}, 'Kind', 'Application');
linkToModel(comp(1), 'RadarProc_SWC');
linkToModel(comp(2), 'AccCtrl_SWC');
linkToModel(comp(3), 'LongCmd_SWC');

% liaisons internes : ports de même nom
connect(arch, comp(1), comp(2));   % Distance, LeadSpeed, TargetValid, EgoSpeed
connect(arch, comp(1), comp(3));   % EgoSpeed
connect(arch, comp(2), comp(3));   % AccelRequest

% ports de la composition (entrées capteurs / conducteur, sorties actionneurs)
ext_in = {comp(1), {'RadarDistance', 'RadarRelSpeed', 'RadarValid', 'WheelSpeed'}; ...
          comp(2), {'SetSpeed', 'AccSwitch', 'BrakePedal'}};
for i = 1:size(ext_in, 1)
  for n = ext_in{i, 2}
    p = addPort(arch, 'Receiver', n{1});
    connect(arch, p, port_of(ext_in{i, 1}, n{1}));
  end
end
ext_out = {comp(3), {'EngineTorqueReq', 'BrakeDecelReq'}; comp(2), {'AccState'}};
for i = 1:size(ext_out, 1)
  for n = ext_out{i, 2}
    p = addPort(arch, 'Sender', n{1});
    connect(arch, port_of(ext_out{i, 1}, n{1}), p);
  end
end
layout(arch);
widen_components(name);
save(arch);

dst = fullfile(here, 'results', name);
if exist(dst, 'dir'), rmdir(dst, 's'); end
mkdir(dst);
export(arch, 'ExportedARXMLFolder', dst);
print(['-s' name], '-dpng', '-r150', png);
close_system(name, 0);
fprintf('build_composition: %s.slx saved, ARXML in %s, diagram results/%s.png\n', name, dst, name);
end

function restore_swcs(here, bak, swcs)
% ferme les SWC sans sauvegarder et remet les fichiers d'origine
for i = 1:numel(swcs)
  if bdIsLoaded(swcs{i}), close_system(swcs{i}, 0); end
  copyfile(fullfile(bak, [swcs{i} '.slx']), fullfile(here, [swcs{i} '.slx']), 'f');
end
fprintf('build_composition: SWC models restored (not saved by the composition)\n');
end

function widen_components(name)
% Élargit RadarProc et LongCmd (entrées et sorties sur les mêmes lignes : les libellés se
% chevauchent sinon) et décale vers la droite les blocs situés à droite. Idempotent.
W = 460;                                        % largeur cible (pixels)
for c = {'RadarProc', 'LongCmd'}
  blk = [name '/' c{1}];
  p = get_param(blk, 'Position');
  dx = W - (p(3) - p(1));
  if dx <= 0, continue, end
  others = find_system(name, 'SearchDepth', 1, 'Type', 'block');
  for i = 1:numel(others)
    q = get_param(others{i}, 'Position');
    if ~strcmp(others{i}, blk) && q(1) > p(1)
      set_param(others{i}, 'Position', q + [dx 0 dx 0]);
    end
  end
  set_param(blk, 'Position', p + [0 0 dx 0]);
end
% les liaisons gardent leur ancien tracé après le déplacement : on les redessine entre les
% mêmes ports (tracé automatique). Une liaison ramifiée devient une liaison par destination.
lines = find_system(name, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
pairs = zeros(0, 2);
for i = 1:numel(lines)
  if ~ishandle(lines(i)), continue, end
  src = get_param(lines(i), 'SrcPortHandle');
  dst = get_param(lines(i), 'DstPortHandle');
  for k = 1:numel(dst)
    if src > 0 && dst(k) > 0, pairs(end + 1, :) = [src dst(k)]; end %#ok<AGROW>
  end
end
pairs = unique(pairs, 'rows');
for i = 1:numel(lines)
  if ishandle(lines(i)), delete_line(lines(i)); end
end
for i = 1:size(pairs, 1)
  add_line(name, pairs(i, 1), pairs(i, 2), 'autorouting', 'smart');
end
fprintf('build_composition: %d connections redrawn\n', size(pairs, 1));
end

function p = port_of(c, name)
ps = c.Ports;
p = ps(strcmp({ps.Name}, name));
end
