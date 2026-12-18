function AllResults=run_all_IAPR_figures(varargin)
% Run all 11 IAPR studies. Run this from the project root directory.
% Full paper defaults: MC=20, NDrops=10; 5 trajectory-AO iterations.
% run_all_IAPR_figures('smoke') uses reduced TEST settings, not final results.
root=fileparts(mfilename('fullpath'));
addpath(root);addpath(fullfile(root,'functions'));
AllResults=cell(11,1);
for k=1:11
    fprintf('\n========== IAPR PAPER FIGURE %02d/11 ==========\n',k);
    AllResults{k}=iapr_run_experiment(sprintf('%02d',k),varargin{:});
end
end
