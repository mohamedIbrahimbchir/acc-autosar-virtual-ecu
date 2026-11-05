function build_requirements()
% BUILD_REQUIREMENTS  Import docs/requirements_v2.md into Requirements Toolbox.
%
%   Updates simulink/acc_requirements.slreqx IN PLACE (creates it on the first run),
%   one requirement per ID, grouped by document section. The markdown document is
%   the single source of truth: change the document, then re-run this script.
%
%   Stable internal IDs: model links point to the internal (SID) ID of a requirement,
%   so the set is never rebuilt from scratch. Each requirement is found by its custom
%   Id and updated; new Ids are appended at the end of their group; Ids that are no
%   longer in the document are kept and marked Status = "Deleted" (summary prefixed
%   with [DELETED]) so that existing links still resolve and show up as stale.
%
%   Imported ID families: ACC-F, ACC-S, ACC-V, AEB, SG, SM, SW (requirements) and
%   NCAP, ISO-T (validation scenarios). Not imported: hazards H-xx (they live in
%   docs/hara.md) and the source register S1..S10.
%
%   Custom attributes per requirement:
%     Source        "Source" column of the document
%     Verification  "Verification" column of the document
%     VerifyStatus  "Open [VERIFY]" if the row still contains a [VERIFY] tag,
%                   otherwise "Source checked" or "Design"
%     Section       document section the row comes from
%     Status        "Active" or "Deleted"
%
%   Stage 8 exit criterion: every requirement has an ID, a source and a
%   verification method. The script stops with an error if one is missing.
%
% Usage:  matlab -batch "cd simulink; build_requirements"

here     = fileparts(mfilename('fullpath'));
doc_file = fullfile(here, '..', 'docs', 'requirements_v2.md');
rs_name  = 'acc_requirements';
rs_file  = fullfile(here, [rs_name '.slreqx']);

rows = parse_requirement_tables(doc_file);
check_rows(rows);

% --- Open the existing set (or create it once) ---------------------------
slreq.clear();
if exist(rs_file, 'file')
  rs = slreq.load(rs_file);
  created = false;
else
  rs = slreq.new(rs_file);
  created = true;
end
rs.Description = sprintf(['Imported from docs/requirements_v2.md (ACC-REQ-002) by ' ...
                          'simulink/build_requirements.m, last update %s. Do not edit here: ' ...
                          'edit the document and re-run the script.'], char(datetime('now')));
ensure_attribute(rs, 'Source',       'Source column of ACC-REQ-002');
ensure_attribute(rs, 'Verification', 'Verification method');
ensure_attribute(rs, 'VerifyStatus', 'Open [VERIFY] / Source checked / Design');
ensure_attribute(rs, 'Section',      'Section of ACC-REQ-002');
ensure_attribute(rs, 'Status',       'Active / Deleted (no longer in ACC-REQ-002)');

% --- Groups (one parent per ID family, in document order) ----------------
groups = {
  'ACC-F', 'GRP-ACC-F', '§3 ACC functional requirements (ISO 15622)'
  'ACC-S', 'GRP-ACC-S', '§4 Sensor and perception requirements'
  'ACC-V', 'GRP-ACC-V', '§5 Vehicle model requirements'
  'AEB',   'GRP-AEB',   '§6 AEB - separate emergency function (UN R152)'
  'NCAP',  'GRP-VAL',   '§7 Validation scenario catalogue'
  'ISO-T', 'GRP-VAL',   '§7 Validation scenario catalogue'
  'SG',    'GRP-SG',    '§8.2 Safety goals (HARA draft)'
  'SM',    'GRP-SM',    '§8.3 Safety mechanisms'
  'SW',    'GRP-SW',    '§10 Software architecture and AUTOSAR'
  };
parents = containers.Map();
for g = 1:size(groups, 1)
  if ~isKey(parents, groups{g, 2})
    p = find(rs, 'Type', 'Requirement', 'Id', groups{g, 2});
    if isempty(p)
      p = add(rs, 'Id', groups{g, 2}, 'Summary', groups{g, 3}, 'Type', 'Container');
    else
      p.Summary = groups{g, 3};
    end
    parents(groups{g, 2}) = p;
  end
end

% --- Requirements: update by custom Id, append new ones ------------------
counts = containers.Map();
n_new = 0;
n_upd = 0;
for i = 1:numel(rows)
  r = rows(i);
  req = find(rs, 'Type', 'Requirement', 'Id', r.id);
  if isempty(req)
    g = find(strcmp(groups(:, 1), r.family), 1);
    req = add(parents(groups{g, 2}), 'Id', r.id);      % appended at the end of its group
    n_new = n_new + 1;
  else
    n_upd = n_upd + 1;
  end
  req.Summary = summary_of(r.text);
  req.Description = r.description;
  setAttribute(req, 'Source',       r.source);
  setAttribute(req, 'Verification', r.verification);
  setAttribute(req, 'VerifyStatus', r.status);
  setAttribute(req, 'Section',      r.section);
  setAttribute(req, 'Status',       'Active');
  if isKey(counts, r.family)
    counts(r.family) = counts(r.family) + 1;
  else
    counts(r.family) = 1;
  end
end

% --- Ids no longer in the document: mark Deleted, never remove ------------
all_reqs = find(rs, 'Type', 'Requirement');
doc_ids = {rows.id};
deleted = {};
for i = 1:numel(all_reqs)
  q = all_reqs(i);
  if startsWith(q.Id, 'GRP-') || ismember(q.Id, doc_ids)
    continue;
  end
  setAttribute(q, 'Status', 'Deleted');
  if ~startsWith(q.Summary, '[DELETED] ')
    q.Summary = ['[DELETED] ' q.Summary];
  end
  deleted{end+1} = q.Id; %#ok<AGROW>
end
save(rs);

% --- Report ---------------------------------------------------------------
if created
  fprintf('build_requirements: created %s\n', rs_file);
end
fprintf('build_requirements: %d entries (%d updated, %d new, %d marked Deleted) in %s\n', ...
        numel(rows), n_upd, n_new, numel(deleted), rs_file);
if ~isempty(deleted)
  fprintf('  deleted: %s\n', strjoin(deleted, ', '));
end
for g = 1:size(groups, 1)
  if isKey(counts, groups{g, 1})
    fprintf('  %-6s %3d\n', groups{g, 1}, counts(groups{g, 1}));
  end
end
open_rows = rows(strcmp({rows.status}, 'Open [VERIFY]'));
fprintf('build_requirements: %d entries still contain [VERIFY]:\n', numel(open_rows));
for i = 1:numel(open_rows)
  fprintf('  %s\n', open_rows(i).id);
end
end

% =========================================================================
function rows = parse_requirement_tables(doc_file)
% Read every markdown table whose first column is "ID" and keep the rows
% with an imported ID family.
fid = fopen(doc_file, 'r', 'n', 'UTF-8');
txt = fread(fid, '*char')';
fclose(fid);
lines = regexp(txt, '\r?\n', 'split');

families = {'ACC-F', 'ACC-S', 'ACC-V', 'AEB', 'NCAP', 'ISO-T', 'SG', 'SM', 'SW'};
rows = struct('id', {}, 'family', {}, 'text', {}, 'description', {}, ...
              'source', {}, 'verification', {}, 'status', {}, 'section', {});
section = '';
header = {};
for k = 1:numel(lines)
  ln = strtrim(lines{k});
  if startsWith(ln, '#')
    section = strtrim(regexprep(ln, '^#+', ''));
    header = {};
    continue;
  end
  if ~startsWith(ln, '|')
    header = {};
    continue;
  end
  cells = split_row(ln);
  if all(cellfun(@(c) ~isempty(regexp(c, '^:?-+:?$', 'once')), cells))
    continue;                                  % separator row |---|---|
  end
  if isempty(header)
    header = cells;                            % first row of a table
    continue;
  end
  if ~strcmpi(header{1}, 'ID')
    continue;
  end
  id = cells{1};
  fam = id_family(id, families);
  if isempty(fam)
    continue;
  end

  text_col = find(ismember(lower(header), ...
    {'requirement', 'safety goal', 'mechanism', 'scenario', 'test'}), 1);
  src_col  = find(startsWith(lower(header), 'source'), 1);
  ver_col  = find(strcmpi(header, 'verification'), 1);

  r.id = id;
  r.family = fam;
  r.text = cell_or_empty(cells, text_col);
  r.source = cell_or_empty(cells, src_col);
  r.verification = cell_or_empty(cells, ver_col);
  % Description: main text + every other column as "Header: value"
  extra = {};
  for c = 2:min(numel(header), numel(cells))
    if ~ismember(c, [text_col, src_col, ver_col]) && ~isempty(cells{c})
      extra{end+1} = sprintf('%s: %s', header{c}, cells{c}); %#ok<AGROW>
    end
  end
  r.description = strjoin([{r.text}, extra], newline);
  full_row = strjoin(cells, ' ');
  if contains(full_row, '[VERIFY')
    r.status = 'Open [VERIFY]';
  elseif startsWith(r.source, 'Design') || startsWith(r.source, 'HARA')
    r.status = 'Design';
  else
    r.status = 'Source checked';
  end
  r.section = section;
  rows(end+1) = r; %#ok<AGROW>
end
end

function check_rows(rows)
% Stage 8 exit criterion + duplicate IDs.
ids = {rows.id};
[u, ~, j] = unique(ids);
dup = u(accumarray(j(:), 1) > 1);
missing = rows(cellfun(@isempty, {rows.source}) | cellfun(@isempty, {rows.verification}) ...
               | cellfun(@isempty, {rows.text}));
msg = '';
if ~isempty(dup)
  msg = [msg sprintf('duplicate IDs: %s\n', strjoin(dup, ', '))];
end
if ~isempty(missing)
  msg = [msg sprintf('missing text, source or verification: %s\n', strjoin({missing.id}, ', '))];
end
if ~isempty(msg)
  error('build_requirements: Stage 8 exit criterion not met:\n%s', msg);
end
end

function ensure_attribute(rs, name, desc)
% Add a custom attribute only if the set does not have it yet.
try
  inspectAttribute(rs, name);
catch
  addAttribute(rs, name, 'Edit', 'Description', desc);
end
end

function cells = split_row(ln)
ln = regexprep(ln, '^\||\|$', '');
cells = strtrim(strsplit(ln, '|'));
cells = regexprep(cells, '\*\*|`', '');      % drop bold and code markup
end

function fam = id_family(id, families)
fam = '';
for f = 1:numel(families)
  if startsWith(id, [families{f} '-'])
    fam = families{f};
    return;
  end
end
end

function v = cell_or_empty(cells, col)
if isempty(col) || col > numel(cells)
  v = '';
else
  v = cells{col};
end
end

function s = summary_of(text)
% First sentence, max 100 characters.
s = regexprep(text, '\s+', ' ');
dot = regexp(s, '\.\s', 'once');
if ~isempty(dot)
  s = s(1:dot);
end
if strlength(s) > 100
  s = [s(1:97) '...'];
end
end
