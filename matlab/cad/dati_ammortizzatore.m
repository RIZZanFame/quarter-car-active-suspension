function a = dati_ammortizzatore(p)
%DATI_AMMORTIZZATORE Quote del CAD Mono_ZF e scala del movimento.
a.corsa = 0.0475;            % m  valore del CAD (e del limite del giunto URDF):
                             %    tappo paraolio -> piattello/piedino, senza
                             %    tampone di fine corsa; nessuna misura archiviata
a.equilibrio = a.corsa/2;    % m  IPOTESI: a veicolo fermo e' a meta' corsa
% Rapporto spostamento ammortizzatore / escursione ruota.
% IPOTESI: +/- travel_max del controllo riempie tutta la corsa.
% Se conosci il rapporto vero del leveraggio, scrivilo qui.
a.rapporto = a.equilibrio/p.travel_max;
end
