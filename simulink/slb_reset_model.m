function slb_reset_model(mdl, folder)
% SLB_RESET_MODEL  New empty model; deletes the .slx and the link file of a previous build.
if bdIsLoaded(mdl)
  close_system(mdl, 0);
end
for f = {[mdl '.slx'], [mdl '~mdl.slmx']}
  p = fullfile(folder, f{1});
  if exist(p, 'file')
    delete(p);
  end
end
new_system(mdl);
load_system(mdl);
end
