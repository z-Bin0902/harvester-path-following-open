"""Compare live decision interventions with their subsequently measured turn errors."""
from pathlib import Path

from matplotlib import font_manager
import matplotlib.pyplot as plt
import numpy as np

from figures import BLUE, GREEN, GRAY, INK, PURPLE, RUST, SOURCE, STUDY, arr, read, save, style


def main():
    cjk = "/System/Library/Fonts/Hiragino Sans GB.ttc"
    font_manager.fontManager.addfont(cjk)
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=cjk).get_name(),
                         "axes.unicode_minus":False,"pdf.fonttype":42,"font.size":10})
    results = STUDY/"closed_loop"
    scores = {}
    for file in ("scores.csv","input_group_scores.csv","top_input_scores.csv"):
        for row in read(results/file):
            if int(row["grid_ms"]) == 10:
                scores[row["case"]] = float(row["bend_rms_cm"])
    colors = {"original":RUST,"preview_response":GREEN,"far_response":"#AE7A15",
              "previous_command_response":PURPLE,"other_response":GRAY,"source_L":BLUE}
    titles = {"original":"原自主右转","preview_response":"三路预瞄响应",
              "far_response":"仅远预瞄响应","previous_command_response":"上一拍命令响应",
              "other_response":"仅互补响应","source_L":"原自主左转"}
    fig,(left,right) = plt.subplots(1,2,figsize=(10.8,4.05),gridspec_kw={"width_ratios":[1.05,1]})
    fig.subplots_adjust(left=.075,right=.974,top=.79,bottom=.17,wspace=.58)
    ids = ["original","preview_response","far_response","previous_command_response","source_L"]
    for name in ids:
        path = SOURCE/"away_L_RL" if name == "source_L" else results/"runs"/("grid10_"+name)
        log = read(path/"series.csv")
        t = arr(log,"t_s")
        mask = (t>=17.2-1e-8) & (t<=19.8+1e-8)
        sign = -1 if name=="source_L" else 1
        label = "原左转镜像值" if name=="source_L" else titles[name]
        lw = 1.3 if name=="source_L" else 1.8
        left.plot(t[mask],sign*np.rad2deg(arr(log,"delta_cmd_rad")[mask]),ds="steps-post",
                  ls="--" if name=="source_L" else "-",lw=lw,color=colors[name],label=label)
    fig.legend(*left.get_legend_handles_labels(),loc="upper center",ncol=5,frameon=False,
               bbox_to_anchor=(.5,1.00),fontsize=9,handlelength=1.8,columnspacing=1.5)
    left.set_title("（a）弯前实际下发的转向命令",loc="left",pad=10)
    left.set(xlabel="从起步计时（s）",ylabel="后轮转向命令（°）",xlim=(17.15,19.85),
             xticks=[17.4,18,18.8,19.4,19.8])
    style(left)
    order=["source_L","original","far_response","previous_command_response","preview_response","other_response"]
    ys=np.arange(len(order))[::-1]
    for y,name in zip(ys,order):
        score=scores[name]
        right.hlines(y,0,score,color=colors[name],lw=1.5,alpha=.65)
        right.scatter(score,y,s=37,color=colors[name],zorder=3)
        right.text(score+.23,y,f"{score:.2f}",ha="left",va="center",color=INK,fontsize=9)
    right.set(yticks=ys,yticklabels=[titles[name] for name in order],ylim=(-.5,5.55),
              xlim=(0,13.9),xticks=[0,3,6,9,12],xlabel="圆弧及出弯后 6 秒横向 RMS（cm）")
    right.set_title("（b）对应的自主跟踪误差",loc="left",pad=10)
    style(right,"x")
    save(fig,"input_group_outcomes")


if __name__ == "__main__":
    main()
