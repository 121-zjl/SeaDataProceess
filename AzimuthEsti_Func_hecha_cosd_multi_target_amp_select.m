function [Azimuth_Out_Struct error_flg] =  AzimuthEsti_Func_hecha_cosd_multi_target_amp_select(inputBuf,Para,DBF_angle,slope_ratio,cross_angle_h)
    %%%%%%%%%%%%%%%%%%%%%%% Function description%%%%%%%%%%%%%%%%%%%%%%
    % 改函数考虑不同方位多个目标的情况，同时尽量避免由于相邻多目标对测向噪声的影响
    %%%%%%%%%%%%%%%%%%%%%%% Function Parametre %%%%%%%%%%%%%%%%%%%%%%%    
    % inputBuf----CFAR输出的结构体，有三个域，示例如下：
        %         SpotNum: 5-------------------------点迹个数
        %         SpotCoordinate: [5x2 double]-------点迹R-D坐标
        %         SpotAmp13beam: [5x13 double]-------每个点迹13波束幅度      
    % Azimuth_Out_Struct----本级输出的结构体，有四个域，示例如下：
        %                    SpotNum: 5--------------点迹个数
        %         SpotCoordinate: [5x2 double]-------点迹R-D坐标
        %            AzimuthEsti: [5x1 double]-------每个点迹的估计方位角     
        %           MaxAmp13Beam: [5x1 double]-------每个点迹在13波束中的最大输出幅度   

   

    error_flg = 0;
    
    Sidelobe_thres=9;%主副瓣比，单位dB，如果与最大值的差小于这个，认为是新的目标，小于这个认为是副瓣，这个值需要再根据数据确认。
     
    %---------阵列参数---------
    ArrayNum = Para.Valid_Cell_num;  %Array Number
    BeamNum = Para.Beam_Num; %Desired plane-wave signals Number
    n = [0:(ArrayNum-1)]';

    %---------设置BeamNum个波束的主指向---------
%     ang1 = linspace(-45,45,BeamNum);
    ang1=DBF_angle;
    ang = ang1/180*pi;
    usvec = sin(ang);    
%     Beam_gap=90/(BeamNum-1)/2;      %相邻两波束间隔
    Beam_gap=diff(ang1);
    Beam_gap=Beam_gap/180*pi;
        
    if(inputBuf.SpotNum>0)%根据方位多目标更新数据矩阵
        TempNum = inputBuf.SpotNum;
%         Azimuth_Out_Struct.SpotNum = TempNum;    %拷贝得到点迹个数￥￥￥￥￥￥￥￥        
%         Azimuth_Out_Struct.SpotCoordinate = inputBuf.SpotCoordinate;%拷贝得到点迹坐标￥￥￥￥￥￥￥￥
%         AzimuthEsti_tmp = zeros(TempNum,1);
%         MaxAmp13Beam_tmp = zeros(TempNum,1);
%         Max_index_tmp= zeros(TempNum,1);
%         figure(100)
        strong_spot_cnt=0;
        real_spot_cnt=0;
%         figure(100)
        for spot_cnt = 1:TempNum
            %----------------取得最大波束的幅度-----------------
            aaa = inputBuf.SpotAmp13beam;
            Amp_13Beam = squeeze(aaa(spot_cnt,:));
%             plot(10*log10(Amp_13Beam+1))
            [Max_Value, Max_index] = max(Amp_13Beam); 
            [pks,locs] = findpeaks(Amp_13Beam);
            
            peak_num=length(pks);%极值点个数
            %计算极值点幅度的dB值
            if(peak_num>1)
                pks_dB=10*log10(pks); 
                Max_Value_dB=10*log10(Max_Value);
                real_pks=find((Max_Value_dB-pks_dB)<Sidelobe_thres);%是目标的极点位置
                real_peak_num=length(real_pks);
                if(real_peak_num>1)
                    for peak_cnt=1:real_peak_num
                        if(locs(real_pks(peak_cnt))==Max_index)%是最大值，取出最大值两侧的点
                            if(Max_index>2&&Max_index<Para.Beam_Num_h-1)
                                inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                                
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-2:Max_index+2));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==0))%左侧四个为1，取目标点和右侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index:Max_index+1)=aaa(spot_cnt,Max_index:Max_index+1);
                                elseif((max_value_pos(1)==0)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==1))%右侧四个为1，取目标点和左侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index)=aaa(spot_cnt,Max_index-1:Max_index);
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                                end
                            elseif(Max_index==1)
                                inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                                inputBuf.SpotAmp13beam(spot_cnt,Max_index:Max_index+1)=aaa(spot_cnt,Max_index:Max_index+1);                                
                            elseif(Max_index==Para.Beam_Num_h)
                                inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                                inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index)=aaa(spot_cnt,Max_index-1:Max_index);
                            elseif(Max_index==2) 
                                inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                                
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-1:Max_index+2));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%左侧四个为1，取目标点和左侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index)=aaa(spot_cnt,Max_index-1:Max_index);
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                                end                                
                            elseif(Max_index==Para.Beam_Num_h-1)
                                inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                                
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-2:Max_index+1));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%左侧四个为1，取目标点和右侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index:Max_index+1)=aaa(spot_cnt,Max_index:Max_index+1);
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                                end                                
                            end
                        else%不是最大值，增加新的目标，取出极值点两侧的点
                            inputBuf.SpotNum=inputBuf.SpotNum+1;
                            inputBuf.SpotCoordinate(inputBuf.SpotNum,:) = inputBuf.SpotCoordinate(spot_cnt,:);  %原始点迹多普勒、距离坐标
                            
                            inputBuf.SpotAmp13beam(inputBuf.SpotNum,:) = aaa(spot_cnt,:); 
                            if(locs(real_pks(peak_cnt))>2&&locs(real_pks(peak_cnt))<Para.Beam_Num_h-1)
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,:)=0;
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,locs(real_pks(peak_cnt))-2:locs(real_pks(peak_cnt))+2));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==0))%左侧四个为1，取目标点和右侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1);
                                elseif((max_value_pos(1)==0)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==1))%右侧四个为1，取目标点和左侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt)))=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt)));
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1);                                      
                                end                                
                            elseif(locs(real_pks(peak_cnt))==1)
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,:)=0;
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1);                             
                            elseif(locs(real_pks(peak_cnt))==Para.Beam_Num_h)
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,:)=0;
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt)))=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))); 
                            elseif(locs(real_pks(peak_cnt))==2)
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,:)=0;
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+2));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%四个为1，取目标点和左侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt)))=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt)));
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1);                                      
                                end                                   
                             elseif(locs(real_pks(peak_cnt))==(Para.Beam_Num_h-1))
                                inputBuf.SpotAmp13beam(inputBuf.SpotNum,:)=0;
                                %判断是否存在临近的极点或者临近的大值，二者应该判断条件是相同的，临近极点肯定也有临近大值
                                %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                                amp_nearby_dB=10*log10(aaa(spot_cnt,locs(real_pks(peak_cnt))-2:locs(real_pks(peak_cnt))+1));
                                max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                                if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%四个为1，取目标点和右侧一个点
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt)):locs(real_pks(peak_cnt))+1);
                                else%取中间三个
                                  inputBuf.SpotAmp13beam(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1)=aaa(spot_cnt,locs(real_pks(peak_cnt))-1:locs(real_pks(peak_cnt))+1);                                      
                                end                                    
                            end                            
                            
                        end
                    end 
                else
                    if(Max_index>2&&Max_index<Para.Beam_Num_h-1)
                        inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                        %判断是否存在临近的大值
                        %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                        amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-2:Max_index+2));
                        max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                        if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==0))%左侧四个为1，取目标点和右侧一个点
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index:Max_index+1)=aaa(spot_cnt,Max_index:Max_index+1);
                        elseif((max_value_pos(1)==0)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1)&&(max_value_pos(5)==1))%右侧四个为1，取目标点和左侧一个点
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index)=aaa(spot_cnt,Max_index-1:Max_index);
                        else%取中间三个
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                        end
                    elseif(Max_index==2)
                        inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                        %判断是否存在临近的大值
                        %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                        amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-1:Max_index+2));
                        max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                        if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%四个为1，取目标点左侧一个点
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index)=aaa(spot_cnt,Max_index-1:Max_index);
                        else%取中间三个
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                        end                        
                    elseif(Max_index==(Para.Beam_Num_h-1))
                        inputBuf.SpotAmp13beam(spot_cnt,:)=0;
                        %判断是否存在临近的大值
                        %正常的极值点旁边应该只有一个比旁瓣幅度高的点
                        amp_nearby_dB=10*log10(aaa(spot_cnt,Max_index-2:Max_index+1));
                        max_value_pos=amp_nearby_dB>(Max_Value_dB-Sidelobe_thres);%获得大于旁瓣的点的位置
                        if((max_value_pos(1)==1)&&(max_value_pos(2)==1)&&(max_value_pos(3)==1)&&(max_value_pos(4)==1))%四个为1，取目标点和右侧一个点
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index:Max_index+1)=aaa(spot_cnt,Max_index:Max_index+1);
                        else%取中间三个
                          inputBuf.SpotAmp13beam(spot_cnt,Max_index-1:Max_index+1)=aaa(spot_cnt,Max_index-1:Max_index+1);                                      
                        end
                    end
                end
            end
        end
        TempNum = inputBuf.SpotNum;
        
        for spot_cnt = 1:TempNum
            aaa = inputBuf.SpotAmp13beam;
            Amp_13Beam = squeeze(aaa(spot_cnt,:));
            [Max_Value, Max_index] = max(Amp_13Beam);             

%             MaxAmp13Beam_tmp(spot_cnt) = Max_Value;        %将最大值赋给输出幅度 
%             Max_index_tmp(spot_cnt) = Max_index;           %将最大值波束号输出 
            %---------设置相邻波束的主指向，并计算比幅测角的必要参数---------            
            %最大值在边缘的直接丢弃
            if(Max_index>1&&Max_index<Para.Beam_Num_h)         %中间的波束
                if(Amp_13Beam(Max_index-1)>Amp_13Beam(Max_index+1)) %左边的波束幅度高
                    left_beam_id = Max_index-1;
                    right_beam_id = Max_index;
                else
                    left_beam_id = Max_index;
                    right_beam_id = Max_index+1;
                end
                Left_Mag = Amp_13Beam(left_beam_id);            	
                Right_Mag = Amp_13Beam(right_beam_id);
            
                if((Left_Mag>0)&&(Right_Mag>0))
        %             plot(Amp_13Beam);
                    strong_spot_cnt=strong_spot_cnt+1;

                    cha_db(strong_spot_cnt)=abs(10*log10(Left_Mag)-10*log10(Right_Mag));
                    if(cha_db(strong_spot_cnt)<5)%剔除不合理幅度差
                        real_spot_cnt=real_spot_cnt+1;
                        %% 和差测角
                        he=sqrt(Left_Mag)+sqrt(Right_Mag);
                        cha=sqrt(Left_Mag)-sqrt(Right_Mag);
                        cha_to_he_ratio=cha/he;

%                         bore_sight=mean(ang1(left_beam_id:right_beam_id));
                        bore_sight=cross_angle_h(left_beam_id);
                        theta_estimate=cha_to_he_ratio*slope_ratio(left_beam_id);
                        AzimuthEsti_tmp(real_spot_cnt) = bore_sight-theta_estimate;%得到monopulse测角值
        %                 bore_sight-theta_estimate
        %                 inputBuf.SpotCoordinate(spot_cnt,:)
                        MaxAmp13Beam_tmp(real_spot_cnt) = Max_Value;        %将最大值赋给输出幅度 
                        Max_index_tmp(real_spot_cnt) = Max_index;           %将最大值波束号输出 
                        Azimuth_Out_Struct.SpotCoordinate(real_spot_cnt,:) = inputBuf.SpotCoordinate(spot_cnt,:);%拷贝得到点迹坐标￥￥￥￥￥￥￥￥
                    end
                end                
            end        


            
%             theta_halfPower = 10.3/180*pi/cos(mean(ang(left_beam_id:right_beam_id)));%半功率点宽度left_beam_id:
%             Km = 8*log(2)*Beam_gap/theta_halfPower^2;    
% 
%             ratio = log(Right_Mag/Left_Mag);
%             theta_offset = ratio/Km;
% 
%             bore_sight = asin(mean(usvec(left_beam_id:right_beam_id)));
%             tmp = theta_offset+bore_sight;
%             theta_estimate = tmp/pi*180;
%             AzimuthEsti_tmp(spot_cnt) = theta_estimate;%得到monopulse测角值              
        end
        if(real_spot_cnt>0)
            Azimuth_Out_Struct.SpotNum = real_spot_cnt;    %拷贝得到点迹个数￥￥￥￥￥￥￥￥
            Azimuth_Out_Struct.AzimuthEsti = AzimuthEsti_tmp;  %获得各点迹测角值￥￥￥￥￥￥￥￥
            Azimuth_Out_Struct.MaxAmp13Beam = MaxAmp13Beam_tmp;%获得各点最大幅度￥￥￥￥￥￥￥￥ 
            Azimuth_Out_Struct.Max_index =Max_index_tmp;%获得各点最大幅度所在波束
        else
            Azimuth_Out_Struct.SpotNum = 0;    %无点迹￥￥￥￥￥￥￥￥  
        end
    else
        Azimuth_Out_Struct.SpotNum = 0;    %无点迹￥￥￥￥￥￥￥￥        
    end
    clear inputBuf
