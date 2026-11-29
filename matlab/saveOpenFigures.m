% Explicitly save the currently open figures as PNGs; do not rerun simulations.
figures=findall(groot,'Type','figure');
assert(~isempty(figures),'controls:Figures','No open figures to save.');
folder=fullfile(fileparts(mfilename('fullpath')),'output',...
    ['figures_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder);
for i=1:numel(figures)
    name=regexprep(figures(i).Name,'[^a-zA-Z0-9_-]+','_');
    if isempty(name), name='Figure'; end
    file=fullfile(folder,sprintf('%02d_%s.png',i,name));
    exportgraphics(figures(i),file,'Resolution',200);
end
fprintf('Saved %d figures to:\n%s\n',numel(figures),folder);
