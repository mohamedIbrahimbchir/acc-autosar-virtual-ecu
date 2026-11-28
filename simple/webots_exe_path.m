function [exe, source] = webots_exe_path()
% WEBOTS_EXE_PATH  Chemin de webots.exe utilisé par run_webots_demo.
%   Si la variable d'environnement WEBOTS_HOME est définie (dossier d'installation de
%   Webots, par ex. C:\Program Files\Webots), exe = WEBOTS_HOME\msys64\mingw64\bin\webots.exe.
%   Sinon : chemin par défaut C:\Program Files\Webots\msys64\mingw64\bin\webots.exe.
%   source = 'WEBOTS_HOME' ou 'default'. Erreur claire si le fichier n'existe pas.
DEFAULT_HOME = 'C:\Program Files\Webots';
home = getenv('WEBOTS_HOME');
if isempty(strtrim(home))
  home = DEFAULT_HOME;
  source = 'default';
else
  home = strtrim(home);
  source = 'WEBOTS_HOME';
end
exe = fullfile(home, 'msys64', 'mingw64', 'bin', 'webots.exe');
if ~isfile(exe)
  error('webots_exe_path:notFound', ['webots.exe introuvable : %s (source : %s). ' ...
    'Définir WEBOTS_HOME sur le dossier d''installation de Webots R2025a.'], exe, source);
end
end
