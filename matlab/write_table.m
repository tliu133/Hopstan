function write_table(path, names, values)
fid = fopen(path, 'w');
if fid < 0, error('cannot write %s', path); end
fprintf(fid, '%s\n', strjoin(names, ','));
for i = 1:size(values, 1)
    fprintf(fid, '%s\n', strjoin(arrayfun(@(x) sprintf('%.5g', x), values(i, :), ...
            'UniformOutput', false), ','));
end
fclose(fid);
end
