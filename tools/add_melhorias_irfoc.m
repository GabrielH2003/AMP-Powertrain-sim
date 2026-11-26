function add_melhorias_irfoc(mdl)
%ADD_MELHORIAS_IRFOC  Acrescenta tres melhorias ao controle IRFOC, cada uma com uma
%   chave no Model Workspace (1 = ligada, 0 = comportamento anterior, identico):
%
%     use_fw_margin  O enfraquecimento de campo passa a regular Vmag em
%                    Fw_margin*V_lim (0,95 do teto) em vez do proprio teto. O parametro
%                    Fw_margin ja existia no script, mas nenhum bloco o usava: o FW
%                    regulava a tensao exatamente no limite de saturacao, sem margem
%                    para as malhas de corrente.
%     use_fluxo      Modelo de fluxo do rotor i_mr = Idm/(Tau_r*s + 1), discretizado
%                    em Amostragem, usado onde antes entrava Idref ou Idm:
%                    escorregamento (Iq/(Tau_r*i_mr)), Iq = T/(Kt*i_mr) e a parcela de
%                    forca contraeletromotriz do feedforward do eixo q.
%     use_iq_lim_v   Iq limitado tambem pela tensao disponivel (elipse de tensao em
%                    regime, com Rs), alem do circulo de corrente Iq_sat.
%
%   Tudo fica num subsistema novo dentro de Controladores, "Fluxo do Rotor e Limite de
%   Iq". Fora dele, so tres From mudam de tag (Idref -> imr_div no calculo de Iq e no
%   escorregamento; Iq_sat -> Iq_lim na saturacao de Iq), o ganho do V_lim do FW passa
%   a incluir Fw_margin, e o feedforward do eixo q ganha um produto We*imr_ff.
%
%   add_melhorias_irfoc                       % pwtsimplificado_longitudinal
%   add_melhorias_irfoc('pwtsimplificado')

if nargin < 1 || isempty(mdl), mdl = 'pwtsimplificado_longitudinal'; end
if ~bdIsLoaded(mdl), load_system(mdl); end
C   = [mdl '/Controladores'];
M   = [mdl '/Motor'];
FFq = [C '/Feed Forward eixo Q'];
sub = [C '/Fluxo do Rotor e Limite de Iq'];

%% 1) Parametros no Model Workspace
mws  = get_param(mdl, 'ModelWorkspace');
code = mws.MATLABCode;
marca = '%% --- Melhorias de controle IRFOC';
if ~contains(code, marca)
    code = [code newline newline marca ' (tools/add_melhorias_irfoc.m) ---' newline ...
        'use_fw_margin = 1 ;    % 1: FW regula Vmag em Fw_margin*V_lim (margem de tensao p/ as malhas de corrente)' newline ...
        'use_fluxo     = 1 ;    % 1: i_mr = Idm/(Tau_r*s+1) no escorregamento, em Iq = T/(Kt*i_mr) e no FF do eixo q' newline ...
        'use_iq_lim_v  = 1 ;    % 1: Iq limitado tambem pela elipse de tensao' newline ...
        'Vlim_iq = Vmax ;       % tensao do limite de Iq: o teto (o FW ja segura Fw_margin abaixo dele)' newline ...
        'a_imr = exp(-Amostragem/Tau_r) ; % polo discreto do modelo de fluxo (~0.9979)' newline];
    mws.MATLABCode = code;
    evalc('mws.reload');
end

%% 2) Referencia do FW com margem
g = find_system(C, 'SearchDepth', 1, 'BlockType', 'Gain', 'Gain', 'Modulation_Target');
if ~isempty(g)
    set_param(g{1}, 'Gain', 'Modulation_Target*(1 - use_fw_margin*(1 - Fw_margin))');
end

%% 3) Subsistema novo: fluxo do rotor e limite de Iq
if getSimulinkBlockHandle(sub) < 0
    bl = find_system(C, 'SearchDepth', 1, 'Type', 'block');
    ymax = -inf; xmin = inf;
    for i = 2:numel(bl)
        p = get_param(bl{i}, 'Position'); ymax = max(ymax, p(4)); xmin = min(xmin, p(1));
    end
    add_block('built-in/Subsystem', sub, 'Position', [xmin ymax+80 xmin+220 ymax+150]);

    % i_mr[k] = a*i_mr[k-1] + (1-a)*Idm[k], partindo de Imag (rotor pre-magnetizado,
    % como o inversor faz antes de liberar torque)
    add_block('built-in/From',          [sub '/From_Idm'],   'GotoTag', 'Idm');
    % Idm e We entram com 1/z: a malha discreta do powergui tem transmissao direta
    % (tensao -> corrente), e sem o atraso ha laco algebrico Idm -> i_mr -> Iq ->
    % escorregamento -> angulo -> tensao -> Idm. Uma amostra de atraso e o que o DSP
    % real tambem teria.
    add_block('built-in/UnitDelay',     [sub '/UD_Idm'],     'InitialCondition', '0', 'SampleTime', 'Amostragem');
    add_block('built-in/Gain',          [sub '/G_1ma'],      'Gain', '1-a_imr');
    add_block('built-in/Sum',           [sub '/Sum_imr'],    'Inputs', '++');
    add_block('built-in/UnitDelay',     [sub '/UD_imr'],     'InitialCondition', 'Imag', 'SampleTime', 'Amostragem');
    add_block('built-in/Gain',          [sub '/G_a'],        'Gain', 'a_imr');
    add_block('built-in/Goto',          [sub '/Goto_imr'],   'GotoTag', 'imr', 'TagVisibility', 'global');
    add_block('built-in/From',          [sub '/From_Iqsat'], 'GotoTag', 'Iq_sat');
    add_block('built-in/From',          [sub '/From_Idref'], 'GotoTag', 'Idref');
    add_block('built-in/From',          [sub '/From_We'],    'GotoTag', 'We');
    add_block('built-in/UnitDelay',     [sub '/UD_We'],      'InitialCondition', '0', 'SampleTime', 'Amostragem');
    add_block('built-in/Constant',      [sub '/Par'],        'Value', ...
        '[Vlim_iq, sigma*Ls, (Lm^2)/Lr, Rs, use_fluxo, use_iq_lim_v, Imag]');
    add_block('simulink/User-Defined Functions/MATLAB Function', [sub '/Calc']);
    add_block('built-in/Goto', [sub '/Goto_Iqlim'],  'GotoTag', 'Iq_lim',  'TagVisibility', 'global');
    add_block('built-in/Goto', [sub '/Goto_imrdiv'], 'GotoTag', 'imr_div', 'TagVisibility', 'global');
    add_block('built-in/Goto', [sub '/Goto_imrff'],  'GotoTag', 'imr_ff',  'TagVisibility', 'global');

    ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [sub '/Calc']);
    ch.Script = strjoin({ ...
'function [Iq_lim, imr_div, imr_ff] = Calc(Iq_sat, Idm, Idref, imr, We, p)'
'% p = [Vlim_iq, sigma*Ls, Lm^2/Lr, Rs, use_fluxo, use_iq_lim_v, Imag]'
'Vlim = p(1); sLs = p(2); Lm2Lr = p(3); Rs = p(4); Imag = p(7);'
'if p(5) > 0.5'
'    imr_div = max(imr, 0.05*Imag);   % evita divisao por ~0 no escorregamento e em Iq'
'    imr_ff  = imr;'
'else'
'    imr_div = Idref;                  % comportamento anterior'
'    imr_ff  = Idm;'
'end'
'Iq_lim = Iq_sat;'
'if p(6) > 0.5'
'    % Regime: Vd = Rs*Id - w*sLs*Iq ;  Vq = Rs*Iq + w*(sLs*Id + Lm2Lr*imr)'
'    % |V|^2 <= Vlim^2  ->  a*Iq^2 + b*Iq + c <= 0'
'    w   = abs(We);'
'    Vd0 = Rs*Idm;'
'    Vq0 = w*(sLs*Idm + Lm2Lr*imr_ff);'
'    a = (w*sLs)^2 + Rs^2;'
'    b = 2*(-Vd0*w*sLs + Vq0*Rs);'
'    c = Vd0^2 + Vq0^2 - Vlim^2;'
'    d = b^2 - 4*a*c;'
'    if d > 0'
'        IqV = (-b + sqrt(d))/(2*a);'
'    else'
'        IqV = 0;'
'    end'
'    Iq_lim = min(Iq_sat, max(IqV, 0));'
'end'}, newline);
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime  = 'Amostragem';

    L = @(a, b) add_line(sub, a, b, 'autorouting', 'on');
    L('From_Idm/1', 'UD_Idm/1');    L('UD_Idm/1', 'G_1ma/1');   L('G_1ma/1', 'Sum_imr/1');
    L('Sum_imr/1', 'UD_imr/1');     L('UD_imr/1', 'G_a/1');      L('G_a/1', 'Sum_imr/2');
    L('Sum_imr/1', 'Goto_imr/1');
    L('From_Iqsat/1', 'Calc/1');    L('UD_Idm/1', 'Calc/2');     L('From_Idref/1', 'Calc/3');
    L('Sum_imr/1', 'Calc/4');       L('From_We/1', 'UD_We/1');   L('UD_We/1', 'Calc/5');
    L('Par/1', 'Calc/6');
    L('Calc/1', 'Goto_Iqlim/1');    L('Calc/2', 'Goto_imrdiv/1'); L('Calc/3', 'Goto_imrff/1');
    Simulink.BlockDiagram.arrangeSystem(sub);   % subsistema novo: pode arrumar
end

%% 4) Tres From passam a ler os sinais novos
retag(C, 'Idref',  'imr_div', 'Divide');            % Iq = T/(Kt*i_mr)
retag(C, 'Iq_sat', 'Iq_lim',  '');                  % saturacao de Iq
retag(M, 'Idref',  'imr_div', '');                  % escorregamento

%% 5) Feedforward do eixo q: parcela Lm^2/Lr passa a usar We*imr_ff
if getSimulinkBlockHandle([FFq '/P_imr']) < 0
    bl = find_system(FFq, 'SearchDepth', 1, 'Type', 'block');
    ymax = -inf; xmin = inf;
    for i = 2:numel(bl)
        p = get_param(bl{i}, 'Position'); ymax = max(ymax, p(4)); xmin = min(xmin, p(1));
    end
    add_block('built-in/From',    [FFq '/From_imrff'], 'GotoTag', 'imr_ff', 'Position', [xmin ymax+40 xmin+60 ymax+60]);
    add_block('built-in/Product', [FFq '/P_imr'],      'Position', [xmin+120 ymax+30 xmin+150 ymax+70]);
    delete_line(FFq, 'Product1/1', 'Gain12/1');
    add_line(FFq, 'From3/1', 'P_imr/1', 'autorouting', 'on');
    add_line(FFq, 'From_imrff/1', 'P_imr/2', 'autorouting', 'on');
    add_line(FFq, 'P_imr/1', 'Gain12/1', 'autorouting', 'on');
end
fprintf('Melhorias IRFOC aplicadas em %s (chaves use_fw_margin, use_fluxo, use_iq_lim_v).\n', mdl);
end

function retag(sys, de, para, destino)
% Troca a tag de um From. Se 'destino' for dado, so o From que alimenta esse bloco.
f = find_system(sys, 'SearchDepth', 1, 'BlockType', 'From', 'GotoTag', de);
for i = 1:numel(f)
    if ~isempty(destino)
        ph = get_param(f{i}, 'PortHandles'); l = get_param(ph.Outport, 'Line');
        if ~any(strcmp(get_param(get_param(l, 'DstBlockHandle'), 'Name'), destino)), continue, end
    end
    set_param(f{i}, 'GotoTag', para);
end
end
