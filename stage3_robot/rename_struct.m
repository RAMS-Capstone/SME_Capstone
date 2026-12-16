function n = rename_struct(sys, from, to)
% RENAME_STRUCT  Every block parameter under sys that references from.xxx (whole word) -> to.xxx.
%   Returns the count. Used by build_stage3_j4 (act -> act4) and build_stage3_j6 (act -> act6).
blks = find_system(sys, 'LookUnderMasks','all', 'FollowLinks','on', 'Type','Block');
pat = ['(?<![\w.])' from '\.'];
n = 0;
for k = 1:numel(blks)
    dp = get_param(blks{k}, 'DialogParameters');
    if ~isstruct(dp), continue; end
    f = fieldnames(dp);
    for i = 1:numel(f)
        try
            v = get_param(blks{k}, f{i});
        catch
            continue
        end
        if ~ischar(v), continue; end
        w = regexprep(v, pat, [to '.']);
        if strcmp(v, w), continue; end
        try
            set_param(blks{k}, f{i}, w); n = n + 1;
        catch err
            warning('Could not rename %s in %s: %s', f{i}, blks{k}, err.message);
        end
    end
end
end
