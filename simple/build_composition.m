function build_composition()
% BUILD_COMPOSITION  Modèle d'architecture AUTOSAR ACC_Composition.slx : 3 composants liés aux
% modèles RadarProc_SWC, AccCtrl_SWC, LongCmd_SWC, connectés ; export de l'ARXML de la
% composition dans simple/results/ACC_Composition/.
% Usage (dans simple/) : build_composition

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
old = cd(here);
c = onCleanup(@() cd(old));

name = 'ACC_Composition';
if bdIsLoaded(name), close_system(name, 0); end
if exist(fullfile(here, [name '.slx']), 'file'), delete(fullfile(here, [name '.slx'])); end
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
save(arch);

dst = fullfile(here, 'results', name);
if exist(dst, 'dir'), rmdir(dst, 's'); end
mkdir(dst);
export(arch, 'ExportedARXMLFolder', dst);
print(['-s' name], '-dpng', '-r150', fullfile(here, 'results', [name '.png']));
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

function p = port_of(c, name)
ps = c.Ports;
p = ps(strcmp({ps.Name}, name));
end
