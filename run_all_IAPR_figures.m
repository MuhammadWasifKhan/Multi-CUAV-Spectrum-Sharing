function AllResults=run_all_IAPR_figures(varargin)
% Run all nine IAPR paper experiments.
% Full settings: MC=200, NDrops=10.
% Smoke mode uses reduced diagnostic settings.

root=fileparts(mfilename('fullpath'));
addpath(root);
addpath(fullfile(root,'functions'));

ids=[1 2 3 4 5 6 7 9 11];
AllResults=cell(numel(ids),1);

for k=1:numel(ids)
    fprintf('\n========== IAPR STUDY %02d ==========\n',ids(k));
    AllResults{k}=iapr_run_experiment(sprintf('%02d',ids(k)),varargin{:});
end
end
