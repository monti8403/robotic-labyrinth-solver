function [roll, pitch] = rigioca_controllo(D, c)
% RIGIOCA_CONTROLLO  Porting riga per riga di control.py (SingleAxisPID, axes_to_tilt, BacklashCompensator)
% e del ramo di controllo di main.py, rigiocato sui valori registrati (x_filt, y_filt, vx, vy, dt, waypoint).
% Serve a verificare che il simulatore usi la stessa logica del codice: i comandi devono coincidere
% con roll_cmd_deg / pitch_cmd_deg del CSV. c: struct con kp ki kd il h bRoll bPitch.
lim = 6;  trim = [2.0 -0.9];                       % roll_trim, pitch_trim (config)
I = [0 0];  dir = [0 0];  anc = [NaN NaN];        % [x y] per il PID, [roll pitch] per il compensatore
bc = [c.bRoll c.bPitch];
n = height(D);  roll = zeros(n, 1);  pitch = roll;  last = trim;
for k = 1:n
    if D.failsafe(k)                                % pid.reset(): integrale e compensatori
        I = [0 0];  dir = [0 0];  anc = [NaN NaN];  out = trim;
    elseif D.ball_found(k)
        e = [D.wp_x_mm(k) - D.x_filt_mm(k), D.wp_y_mm(k) - D.y_filt_mm(k)];
        v = [D.vx_mm_s(k), D.vy_mm_s(k)];  dt = D.dt_ms(k)/1000;  u = [0 0];
        for a = 1:2                                 % SingleAxisPID.update
            p = c.kp*e(a);  d = -c.kd*v(a);
            pint = max(-c.il, min(c.il, I(a) + e(a)*dt));
            uu = p + c.ki*pint + d;
            if (abs(uu) <= lim) || (uu > lim && e(a) < 0) || (uu < -lim && e(a) > 0), I(a) = pint; end
            u(a) = max(-lim, min(lim, p + c.ki*I(a) + d));
        end
        cmd = [u(2), -u(1)] + trim;                 % axes_to_tilt (invert_x = invert_y = true) + trim
        for a = 1:2                                 % BacklashCompensator.apply
            if bc(a) > 1e-9
                if isnan(anc(a))
                    anc(a) = cmd(a);
                elseif dir(a) == 0
                    if cmd(a) - anc(a) >= c.h - 1e-12, dir(a) = 1; anc(a) = cmd(a);
                    elseif cmd(a) - anc(a) <= -c.h + 1e-12, dir(a) = -1; anc(a) = cmd(a); end
                elseif dir(a) > 0
                    if cmd(a) > anc(a), anc(a) = cmd(a);
                    elseif cmd(a) <= anc(a) - c.h + 1e-12, dir(a) = -1; anc(a) = cmd(a); end
                else
                    if cmd(a) < anc(a), anc(a) = cmd(a);
                    elseif cmd(a) >= anc(a) + c.h - 1e-12, dir(a) = 1; anc(a) = cmd(a); end
                end
                cmd(a) = cmd(a) + 0.5*bc(a)*dir(a);
            end
        end
        out = max(-lim, min(lim, cmd));
    else
        out = last;                                 % pallina persa per poco: tiene l'ultimo comando
    end
    roll(k) = out(1);  pitch(k) = out(2);  last = out;
end
end
