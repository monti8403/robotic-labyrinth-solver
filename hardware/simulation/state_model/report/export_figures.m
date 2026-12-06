%% EXPORT_FIGURES  Regenerate every figure and Simulink diagram of steps 1-4 as English PNGs for the report
% F5 (or matlab -batch "run('.../report/export_figures.m')"). For each step it
%   1. runs the step script (passoN/passoN_*.m, which regenerates its own .slx) with the console
%      captured by diary in tempdir (console_passoN.txt);
%   2. translates every visible string of every figure (Italian -> English table below), checks that
%      no Italian is left, switches the figure to the light theme and exports it at 150 dpi to
%      report/figures/figNN_stepN_*.png;
%   3. loads the regenerated Simulink model, renames the Italian block names IN MEMORY ONLY,
%      prints the diagram to report/figures/diag_stepN_model.png and closes it WITHOUT saving.
% The step scripts and the .slx files on disk are never edited by this script (the scripts rewrite
% their own .slx on every run, that is expected).
% To redo only some steps set  onlySteps = [1 2];  in the workspace before running.

% The step scripts need the BASE workspace (sim() reads K, theta0, ... from there) and start with
% "clear", so everything of this exporter lives in a function workspace (main) that "clear" cannot touch.
if ~exist('onlySteps', 'var'), onlySteps = 1:4; end
export_main(onlySteps, fileparts(mfilename('fullpath')));    % run() changes the current folder: pass the path

%% ------------------------------ FUNCTIONS ------------------------------
function export_main(onlySteps, here)
tAll = tic;
base   = fileparts(here);                      % .../modello_stato
figDir = fullfile(here, 'figures');
logDir = tempdir;   % console logs console_passoN.txt go to the system temp folder
if ~isfolder(figDir), mkdir(figDir); end

%% Italian -> English table for figure strings (regexprep, applied in this order)
% Whole phrases first, then single words. Decimal commas between digits ("0,18") are turned into
% points afterwards, for every string.
RULES = {
 'Piano inclinato di (\d+) gradi, pallina partita da ferma'  'Plate tilted by $1 deg, ball released from rest'
 'Primo comando della corsa del 02/12'                       'First command of the 2 Dec run'
 'Guadagni del 02/12'                                        'Gains of the 2 Dec run'
 ': frame veri e frame del modello'                          ': real frames and model frames'
 'stabile dentro ciascun confine, verso l''origine'          'stable inside each boundary, towards the origin'
 '^t dal primo comando'                                      't from first command'
 '^t dal comando'                                            't from command'
 '^frame \(arrivo al PC\)$'                                  'frames (arrival at PC)'
 '^Solo P\>'                                                 'P only'
 'dai poli'                                                  'from pole placement'
 'piano fuori bolla (\d)'                                   'plate off level by $1'
 'piano fuori bolla'                                         'plate off level'
 'stima del ritardo'                                         'delay estimate'
 'regione di stabilita'''                                    'stability region'
 'risposte con il ritardo'                                   'responses with delay'
 'corsa del 02/12 rifatta dal modello'                       'run of 2 Dec replayed by the model'
 'gradino di 20 mm'                                          'step of 20 mm'
 '02/12 corsa vera'                                          '2 Dec real run'
 'corsa vera'                                                'real run'
 'meno peggio'                                               'least bad'
 'senza ritardo'                                             'no delay'
 'scelto \(passo 3\)'                                        'chosen (step 3)'
 '\<passo (\d)'                                              'step $1'
 '\<Passo (\d)'                                              'Step $1'
 '\<confine\>'                                               'boundary'
 '^comando$'                                                 'command'
 '^pallina x$'                                               'ball x'
 '^riferimento r$'                                           'reference r'
 '^modello:'                                                 'model:'
 'senza gioco'                                               'no backlash'
 'compensato nel software'                                   'compensated in software'
 '\<compensato\>'                                            'compensated'
 'come oggi'                                                 'as is today'
 'inversioni vere'                                           'real reversals'
 'attrito del servo roll'                                    'roll servo stiction'
 'IPOTESI'                                                   'ASSUMPTION'
 '\<gioco\>'                                                 'backlash'
 '\<gradi\>'                                                 'deg'
 };
% Block-name table for the Simulink diagrams (exact names)
BLOCKS = {
 'dati'                          'data'
 'piano fuori bolla'             'plate off level'
 'theta reale'                   'actual theta'
 'errore'                        'error'
 'integrale'                     'integral'
 'x e r'                         'x and r'
 'r campionato'                  'sampled r'
 'filtro EMA'                    'EMA filter'
 'velocita'                      'velocity'
 'somma e*T'                     'sum e*T'
 'ritardo L'                     'delay L'
 'ritardo camera Lcam'           'camera delay Lcam'
 'taglio'                        'saturation'
 'variazione comando'            'command change'
 'verso'                         'direction'
 'compensazione gioco'           'backlash compensation'
 'comando al servo'              'servo command'
 'ritardo PC+seriale+PWM Lact'   'PC+serial+PWM delay Lact'
 'errore servo'                  'servo error'
 '|errore servo|'                '|servo error|'
 'attrito servo'                 'servo stiction'
 'guadagno servo'                'servo gain'
 'velocita max w'                'max speed w'
 'servo attivo'                  'servo active'
 'gioco'                         'backlash'
 'comando e piano'               'command and plate'
 };
% Words that must not survive in any exported string (whole words, case-insensitive)
ITALIAN = ['\<(gradi|grado|gradino|piano|pallina|ritardo|corsa|vera|vero|veri|comando|riferimento|modello|' ...
           'fuori|bolla|poli|dai|passo|scelto|peggio|senza|solo|assestamento|inclinato|partita|ferma|' ...
           'stabile|dentro|ciascun|verso|origine|oggi|compensato|attrito|gioco|inversioni|dal|della|' ...
           'del|dei|nel|come|primo|guadagni|arrivo|ipotesi|errore|integrale|taglio|variazione|dati)\>'];

%% Step table: script, model, expected figure names (plot order), diagram name
S = struct('n', {1, 2, 3, 4}, ...
    'script', {'passo1/passo1_pallina.m', 'passo2/passo2_pid.m', 'passo3/passo3_ritardo.m', 'passo4/passo4_nonlineare.m'}, ...
    'mdl',    {'modello_passo1', 'modello_passo2', 'modello_passo3', 'modello_passo4'}, ...
    'figs',   {{'fig01_step1_ball_on_tilted_plate'}, {'fig02_step2_pid_no_delay'}, ...
               {'fig03_step3_delay_estimate', 'fig04_step3_stability_region', 'fig05_step3_responses_with_delay'}, ...
               {'fig06_step4_replay_of_dec2_run', 'fig07_step4_step20mm_nonlinear'}});
replaced = {};                                 % {step, object, property, original, English}
notes = {};                                    % things that could not be done as planned

for s = S(ismember([S.n], onlySteps))
    tStep = tic;
    fprintf('\n===== STEP %d: running %s =====\n', s.n, s.script);

    % --- 1. run the step script with the console captured in diary
    logFile = fullfile(logDir, sprintf('console_passo%d.txt', s.n));
    if isfile(logFile), delete(logFile); end
    close all;
    diary(logFile);
    try
        runStep(fullfile(base, s.script));
    catch ME
        diary off;  rethrow(ME);
    end
    diary off;
    fprintf('step %d script done in %.0f s, console in %s\n', s.n, toc(tStep), logFile);

    % --- 2. figures: translate, check, light theme, export
    figs = findall(groot, 'Type', 'figure');
    [~, order] = sort([figs.Number]);  figs = figs(order);       % plot order
    assert(numel(figs) == numel(s.figs), 'step %d: expected %d figures, found %d', s.n, numel(s.figs), numel(figs));
    for k = 1:numel(figs)
        fg = figs(k);
        [objs, props] = visibleStrings(fg);
        for j = 1:numel(objs)                  % translate
            old = get(objs{j}, props{j});
            new = translateText(old, RULES);
            if ~isequal(old, new)
                set(objs{j}, props{j}, new);
                replaced(end+1, :) = {s.n, s.figs{k}, props{j}, joinText(old), joinText(new)}; %#ok<SAGROW>
            end
        end
        [objs, props] = visibleStrings(fg);    % check: nothing Italian left
        bad = {};
        for j = 1:numel(objs)
            txt = joinText(get(objs{j}, props{j}));
            if ~isempty(regexpi(txt, ITALIAN, 'once')), bad{end+1} = txt; end %#ok<AGROW>
        end
        assert(isempty(bad), 'step %d %s: Italian left: %s', s.n, s.figs{k}, strjoin(bad, ' | '));
        tidyFigure(fg, s.figs{k});             % legends away from the data
        theme(fg, 'light');
        fg.Color = 'w';
        out = fullfile(figDir, [s.figs{k} '.png']);
        exportgraphics(fg, out, 'Resolution', 150, 'BackgroundColor', 'white');
        fprintf('  exported %s\n', out);
    end
    close all;

    % --- 3. Simulink diagram, block names renamed in memory only, never saved
    out = fullfile(figDir, sprintf('diag_step%d_model.png', s.n));
    load_system(fullfile(base, fileparts(s.script), [s.mdl '.slx']));
    try
        blk = find_system(s.mdl, 'SearchDepth', 1, 'Type', 'Block');
        nRen = 0;
        for j = 1:numel(blk)
            nm = get_param(blk{j}, 'Name');
            i = find(strcmp(BLOCKS(:,1), nm), 1);
            if ~isempty(i)
                set_param(blk{j}, 'Name', BLOCKS{i,2});  nRen = nRen + 1;
                replaced(end+1, :) = {s.n, ['block ' s.mdl], 'Name', nm, BLOCKS{i,2}}; %#ok<SAGROW>
            end
        end
        for b = find_system(s.mdl, 'SearchDepth', 1, 'BlockType', 'ToWorkspace')'   % the block icon shows "out.<VariableName>"
            if strcmp(get_param(b{1}, 'VariableName'), 'dati')
                set_param(b{1}, 'VariableName', 'data');
                replaced(end+1, :) = {s.n, ['block ' s.mdl], 'VariableName', 'dati', 'data'}; %#ok<SAGROW>
            end
        end
        names = get_param(find_system(s.mdl, 'SearchDepth', 1, 'Type', 'Block'), 'Name');
        left = names(~cellfun('isempty', regexpi(names, ITALIAN, 'once')));
        if ~isempty(left), notes{end+1} = sprintf('step %d diagram: Italian block names left: %s', s.n, strjoin(left, ', ')); end %#ok<SAGROW>
        print(['-s' s.mdl], '-dpng', '-r150', out);
        fprintf('  exported %s (%d blocks renamed)\n', out, nRen);
    catch ME
        notes{end+1} = sprintf('step %d diagram: %s', s.n, ME.message); %#ok<SAGROW>
        fprintf(2, '  diagram step %d failed: %s\n', s.n, ME.message);
    end
    close_system(s.mdl, 0);                    % 0 = discard the renamed blocks, do not save
    fprintf('step %d total %.0f s\n', s.n, toc(tStep));
end

%% Report what was replaced
fprintf('\n===== %d strings replaced =====\n', size(replaced, 1));
for j = 1:size(replaced, 1)
    fprintf('step %d | %-38s | %-9s | %s  ->  %s\n', replaced{j,:});
end
fid = fopen(fullfile(logDir, 'figure_translations.txt'), 'w');
for j = 1:size(replaced, 1), fprintf(fid, 'step %d | %s | %s | %s  ->  %s\n', replaced{j,:}); end
fclose(fid);
for j = 1:numel(notes), fprintf('NOTE: %s\n', notes{j}); end
fprintf('\nexport_figures.m finished in %.0f s\n', toc(tAll));
end

function runStep(scriptPath)
% Run a step script exactly as F5 would: in the base workspace (it does "clear; close all; clc;")
evalin('base', sprintf('run(''%s'')', strrep(scriptPath, '''', '''''')));
end

function [objs, props] = visibleStrings(fg)
% every object of the figure that shows text: {handle}, {property name}
objs = {fg};  props = {'Name'};
kinds = {'text', 'String'; 'subplottext', 'String'; 'legend', 'String'; 'constantline', 'Label'};  % titles, labels, sgtitle, legends, xline/yline labels
for k = 1:size(kinds, 1)
    for h = findall(fg, 'Type', kinds{k,1})'
        objs{end+1} = h;  props{end+1} = kinds{k,2}; %#ok<AGROW>
    end
end
for h = findall(fg, 'Type', 'axes')'           % non-numeric tick labels only
    for a = 'XYZ'
        tl = get(h, [a 'TickLabel']);
        if ~isempty(tl) && any(isnan(str2double(cellstr(tl))))
            objs{end+1} = h;  props{end+1} = [a 'TickLabel']; %#ok<AGROW>
        end
    end
end
end

function tidyFigure(fg, name)
% Presentation tweaks only (no data change): move legends off the curves
lg = findall(fg, 'Type', 'legend');
axs = findall(fg, 'Type', 'axes');
[~, i] = sort(arrayfun(@(a) a.Position(2), axs), 'descend');  axs = axs(i);   % top subplot first
switch name
    case 'fig01_step1_ball_on_tilted_plate'    % default canvas is large: shrink it so the text stays readable in a report
        fg.Position(3:4) = [650 420];
    case 'fig02_step2_pid_no_delay'            % oscillation fills the top panel: add headroom, legend on top
        ylim(axs(1), [-10 55]);
        lg.Location = 'north';  lg.Orientation = 'horizontal';
    case 'fig04_step3_stability_region'        % the 2 Dec marker (kp 0.18, kd 0.12) was under the legend
        lg.Location = 'eastoutside';  fg.Position(3) = fg.Position(3) + 230;
    case 'fig06_step4_replay_of_dec2_run'      % top-left hid the real frames at 0.6-0.9 s
        lg.Location = 'northeast';
    case 'fig07_step4_step20mm_nonlinear'      % legends covered the curves in every panel
        for j = 1:numel(lg), lg(j).Location = 'eastoutside'; end
        fg.Position(3) = fg.Position(3) + 150;
end
end

function out = translateText(in, rules)
% Italian -> English for char, string, cellstr; then decimal commas between digits -> points
if iscell(in)
    out = cellfun(@(c) translateText(c, rules), in, 'UniformOutput', false);  return
elseif isstring(in)
    out = string(translateText(cellstr(in), rules));  return
elseif ~ischar(in) || isempty(in)
    out = in;  return
elseif size(in, 1) > 1
    out = translateText(cellstr(in), rules);  return
end
out = in;
for k = 1:size(rules, 1), out = regexprep(out, rules{k,1}, rules{k,2}); end
out = regexprep(out, '(?<=\d),(?=\d)', '.');
end

function s = joinText(t)
% any text property value -> one char row (for checks and for the log)
if isempty(t), s = '';
elseif iscell(t) || isstring(t), s = strjoin(cellstr(t(:))', ' | ');
else, s = char(t(1,:)); end
end
