function [CFAR_out_new,Doppler_spectrum_new] =  Doppler_spectrum_cancel_MTD(CFAR_out,Doppler_spectrum,Para)
%cancle the influnce of micro doppler
     Real_SpotNum=0;
     if(CFAR_out.SpotNum>1)
         for point_cnt=1: CFAR_out.SpotNum
            if(point_cnt==1)
                Real_SpotNum=1;%confirm target number
                CFAR_out_new.SpotNum=1;
                CFAR_out_new.range(Real_SpotNum)=CFAR_out.range(1);
                CFAR_out_new.velocity(Real_SpotNum)=CFAR_out.velocity(1);
                CFAR_out_new.angle(Real_SpotNum)=CFAR_out.angle(1);
                CFAR_out_new.amp(Real_SpotNum)=CFAR_out.amp(1);
                CFAR_out_new.Beam_index(Real_SpotNum)=CFAR_out.Beam_index(1);
                CFAR_out_new.MD_flag(Real_SpotNum)=0;%micro doppler exist flag
                Doppler_spectrum_new=Doppler_spectrum(1,:);

            else
                New_target_flag=1;
                for Real_Cnt=1:1:Real_SpotNum
                    %门限选取还需确认是否过大
                    if((abs((CFAR_out.range(point_cnt)-CFAR_out_new.range(Real_Cnt)))<(Para.Range_th/10*150/1000))&&(abs((CFAR_out.angle(point_cnt)-CFAR_out_new.angle(Real_Cnt)))<Para.Azimuth_th))
                        New_target_flag=0;
                         CFAR_out_new.MD_flag(Real_Cnt)=1;%micro doppler exist
                        if(CFAR_out.amp(point_cnt)>CFAR_out_new.amp(Real_Cnt))
                            CFAR_out_new.range(Real_Cnt)=CFAR_out.range(point_cnt);
                            CFAR_out_new.velocity(Real_Cnt)=CFAR_out.velocity(point_cnt);
                            CFAR_out_new.angle(Real_Cnt)=CFAR_out.angle(point_cnt);
                            CFAR_out_new.amp(Real_Cnt)=CFAR_out.amp(point_cnt); 
                            CFAR_out_new.Beam_index(Real_Cnt)=CFAR_out.Beam_index(point_cnt);
                            Doppler_spectrum_new(Real_Cnt,:)=Doppler_spectrum(point_cnt,:);
                        else
                        end
                        break;
                    else 
                    end
                end
                    if(New_target_flag==1)
                        Real_SpotNum=Real_SpotNum+1;
                        CFAR_out_new.SpotNum=Real_SpotNum;                        
                        CFAR_out_new.range(Real_SpotNum)=CFAR_out.range(point_cnt);
                        CFAR_out_new.velocity(Real_SpotNum)=CFAR_out.velocity(point_cnt);
                        CFAR_out_new.angle(Real_SpotNum)=CFAR_out.angle(point_cnt);
                        CFAR_out_new.amp(Real_SpotNum)=CFAR_out.amp(point_cnt);
                        CFAR_out_new.Beam_index(Real_SpotNum)=CFAR_out.Beam_index(point_cnt);
                        CFAR_out_new.MD_flag(Real_SpotNum)=0;%micro doppler exist flag
                        Doppler_spectrum_new(Real_SpotNum,:)=Doppler_spectrum(point_cnt,:);
                    end
            end
         end
     else
                        CFAR_out_new.SpotNum=CFAR_out.SpotNum;                        
                        CFAR_out_new.range=CFAR_out.range;
                        CFAR_out_new.velocity=CFAR_out.velocity;
                        CFAR_out_new.angle=CFAR_out.angle;
                        CFAR_out_new.amp=CFAR_out.amp;
                        CFAR_out_new.Beam_index=CFAR_out.Beam_index;
                        CFAR_out_new.MD_flag=0;%micro doppler exist flag
                        Doppler_spectrum_new=Doppler_spectrum;
     end
