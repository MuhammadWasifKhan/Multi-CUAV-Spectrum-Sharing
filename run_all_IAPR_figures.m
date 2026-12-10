function AllResults=run_all_IAPR_figures(varargin)
% Run all 9 retained IAPR studies. Run this from the project root directory.
% Full paper defaults: MC=20, NDrops=10; 5 trajectory-AO iterations.
% run_all_IAPR_figures('smoke') uses reduced TEST settings, not final results.
root=fileparts(mfilename('fullpath'));
addpath(root);addpath(fullfile(root,'functions'));
figureIDs=[1 2 3 4 5 6 7 9 11];
AllResults=cell(numel(figureIDs),1);
for k=1:numel(figureIDs)
    fprintf('\n========== IAPR PAPER FIGURE %02d (%d/9) ==========\n',figureIDs(k),k);
    AllResults{k}=iapr_run_experiment(sprintf('%02d',figureIDs(k)),varargin{:});
end
end
