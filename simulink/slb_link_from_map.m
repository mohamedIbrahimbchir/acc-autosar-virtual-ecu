function n = slb_link_from_map(folder, M)
% SLB_LINK_FROM_MAP  Create the requirement links of a trace map (blocks, states,
% transitions) in M.model against acc_requirements.slreqx, then save the link set.
rs = slreq.load(fullfile(folder, 'acc_requirements.slreqx'));
if ~bdIsLoaded(M.model)
  load_system(fullfile(folder, [M.model '.slx']));
end
n = 0;
for i = 1:size(M.blocks, 1)
  n = n + make_links(rs, get_param([M.model '/' M.blocks{i, 1}], 'Handle'), M.blocks{i, 2});
end
if ~isempty(M.chart)
  ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [M.model '/' M.chart]);
  for i = 1:size(M.states, 1)
    n = n + make_links(rs, find(ch, '-isa', 'Stateflow.State', 'Name', M.states{i, 1}), M.states{i, 2});
  end
  all_t = find(ch, '-isa', 'Stateflow.Transition');
  for i = 1:size(M.trans, 1)
    t = all_t(contains({all_t.LabelString}, M.trans{i, 1}));
    n = n + make_links(rs, t(1), M.trans{i, 2});
  end
end
save_system(M.model);
ls = slreq.find('Type', 'LinkSet');
for i = 1:numel(ls)
  save(ls(i));
end
close_system(M.model);
fprintf('%d requirement links created in %s\n', n, M.model);
end

function n = make_links(rs, src, ids)
n = 0;
for k = 1:numel(ids)
  r = find(rs, 'Type', 'Requirement', 'Id', ids{k});
  if isempty(r)
    error('slb_link_from_map: requirement %s not found in the requirement set', ids{k});
  end
  slreq.createLink(src, r);
  n = n + 1;
end
end
