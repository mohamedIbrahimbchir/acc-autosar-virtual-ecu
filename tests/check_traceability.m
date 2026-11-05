function ok = check_traceability(map_fcn)
% CHECK_TRACEABILITY  Check the requirement links of a model against its trace map.
%   For every block, Stateflow state and transition listed in the trace map, the
%   custom Ids of the linked requirements must equal the expected Ids. Also fails on
%   links that do not resolve, links to requirements marked Deleted, and links that
%   are not in the map (extra links).
%   Writes results/traceability_<model>.csv and raises an error if the check fails,
%   so the calling stage test script fails too.
%
%   check_traceability                  % acc_controller_v2 (acc2_trace_map)
%   check_traceability(@acc2_trace_map)
%   check_traceability(@aeb_trace_map)  % aeb_controller
%   check_traceability(@aeb_harness_trace_map)   % brake arbitration in acc_aeb_harness
% Called at the end of every stage test script (stage 9 onwards).

if nargin < 1
  map_fcn = @acc2_trace_map;
end
root = fileparts(fileparts(mfilename('fullpath')));
sl_dir = fullfile(root, 'simulink');
addpath(sl_dir);
M = map_fcn();
mdl = M.model;

rs = slreq.load(fullfile(sl_dir, 'acc_requirements.slreqx')); %#ok<NASGU>
load_system(fullfile(sl_dir, [mdl '.slx']));
if isempty(M.chart)
  ch = [];
  all_t = [];
else
  ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/' M.chart]);
  all_t = find(ch, '-isa', 'Stateflow.Transition');
end

rows = {};
n_expected = 0;
for i = 1:size(M.blocks, 1)
  src = get_param([mdl '/' M.blocks{i, 1}], 'Handle');
  rows(end+1, :) = check_one(['block: ' M.blocks{i, 1}], src, M.blocks{i, 2}); %#ok<AGROW>
  n_expected = n_expected + numel(M.blocks{i, 2});
end
for i = 1:size(M.states, 1)
  src = find(ch, '-isa', 'Stateflow.State', 'Name', M.states{i, 1});
  rows(end+1, :) = check_one(['state: ' M.states{i, 1}], src, M.states{i, 2}); %#ok<AGROW>
  n_expected = n_expected + numel(M.states{i, 2});
end
for i = 1:size(M.trans, 1)
  src = all_t(contains({all_t.LabelString}, M.trans{i, 1}));
  rows(end+1, :) = check_one(['transition: ' strtrim(M.trans{i, 1})], src(1), M.trans{i, 2}); %#ok<AGROW>
  n_expected = n_expected + numel(M.trans{i, 2});
end

% Extra links: total links stored for the model vs. links expected by the map
ls = slreq.find('Type', 'LinkSet');
n_total = 0;
for i = 1:numel(ls)
  if contains(ls(i).Artifact, [mdl '.slx'])
    n_total = n_total + numel(getLinks(ls(i)));
  end
end
extra_ok = n_total == n_expected;
rows(end+1, :) = {'all links of the model', sprintf('%d links', n_expected), ...
                  sprintf('%d links', n_total), ternary(extra_ok, 'OK', 'FAIL (extra or missing links)')};

T = cell2table(rows, 'VariableNames', {'element', 'expected', 'actual', 'result'});
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
writetable(T, fullfile(res_dir, ['traceability_' mdl '.csv']));

bad = T(~strcmp(T.result, 'OK'), :);
ok = isempty(bad);
fprintf('\n=== Traceability check %s: %d elements, %d links -> %s ===\n', mdl, height(T) - 1, ...
        n_total, ternary(ok, 'PASS', 'FAIL'));
if ~ok
  disp(bad);
  close_system(mdl, 0);
  error('check_traceability: %d element(s) of %s have wrong requirement links', height(bad), mdl);
end
close_system(mdl, 0);

  function row = check_one(name, src, expected)
    L = slreq.outLinks(src);
    actual = {};
    problems = {};
    for k = 1:numel(L)
      r = [];
      try
        r = slreq.structToObj(L(k).destination);
      catch
      end
      if isempty(r)
        problems{end+1} = 'unresolved link'; %#ok<AGROW>
        continue;
      end
      actual{end+1} = r.Id; %#ok<AGROW>
      st = '';
      try
        st = getAttribute(r, 'Status');
      catch
      end
      if strcmp(st, 'Deleted')
        problems{end+1} = sprintf('%s is Deleted', r.Id); %#ok<AGROW>
      end
    end
    exp_s = sort(expected);
    act_s = sort(actual);
    if ~isequal(exp_s, act_s)
      problems{end+1} = 'Ids differ';
    end
    if isempty(problems)
      res = 'OK';
    else
      res = ['FAIL: ' strjoin(problems, '; ')];
    end
    row = {name, strjoin(exp_s, ' '), strjoin(act_s, ' '), res};
  end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
