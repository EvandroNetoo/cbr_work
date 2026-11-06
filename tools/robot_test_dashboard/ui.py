"""Shared visual hierarchy for the offline CBR bench."""
import streamlit as st


def apply_theme():
    st.markdown('''<style>
    :root {--bench-ink:#183448; --bench-muted:#506576; --bench-action:#006b60;}
    .stApp {background:#f2f5f7; color:var(--bench-ink);}
    .block-container {padding-top:2rem; padding-bottom:3rem; max-width:1180px;}
    h1,h2,h3 {font-family:Ubuntu,"Noto Sans",sans-serif; color:var(--bench-ink); text-wrap:balance;}
    h1 {font-size:2rem !important; letter-spacing:-.025em;}
    h2 {font-size:1.45rem !important;}
    h3 {font-size:1.12rem !important;}
    p {overflow-wrap:anywhere;}
    [data-testid="stSidebar"] {background:#e6edf1; border-right:1px solid #d1dde3;}
    [data-testid="stSidebar"] h1 {font-size:1.5rem !important;}
    [data-testid="stMetricValue"] {font-variant-numeric:tabular-nums; font-size:1.8rem;}
    [data-testid="stMetricLabel"] {color:var(--bench-muted);}
    .st-key-result_summary {min-height:100px;}
    .st-key-save_status {min-height:28px;}
    [data-testid="stMain"] {overflow-anchor:none;}
    [data-testid="stCaptionContainer"], [data-testid="stCaptionContainer"] p {color:var(--bench-muted);}
    [data-testid="stBaseButton-primary"] {background:#006b60; border-color:#006b60; color:white;}
    [data-testid="stBaseButton-primary"]:hover {background:#00564d; border-color:#00564d; color:white;}
    button:focus-visible,input:focus-visible,textarea:focus-visible,
    [role="tab"]:focus-visible,[role="combobox"]:focus-visible,a:focus-visible {
      outline:3px solid #ad5900 !important; outline-offset:3px;
    }
    .st-key-task_grid [data-testid="stHorizontalBlock"] {flex-wrap:nowrap !important; border-bottom:1px solid #dce4e9; padding:.15rem 0;}
    .st-key-task_grid [data-testid="stColumn"] {min-width:0 !important;}
    .st-key-task_grid [data-testid="stCheckbox"] {min-height:2.75rem;}
    [data-testid="stTabs"] [role="tab"] {min-height:44px;}
    .bench-steps {display:flex; flex-wrap:wrap; gap:.5rem 1.5rem; color:#506576;
      font-size:.9rem; margin:0 0 1.3rem; padding:.75rem 0; border-bottom:1px solid #d1dde3;}
    .bench-steps strong {color:#006b60;}
    .bench-skip {position:absolute;left:-10000px;}
    .bench-skip:focus {position:static;display:inline-block;padding:.5rem;background:white;}
    @media(max-width:640px) {
      .block-container {padding:1rem .8rem 2rem;}
      h1 {font-size:1.6rem !important;}
      .bench-steps {gap:.35rem .8rem;font-size:.8rem;}
      .st-key-result_summary [data-testid="stHorizontalBlock"] {flex-wrap:nowrap !important;}
      .st-key-result_summary [data-testid="stColumn"] {min-width:0 !important;}
      .st-key-result_summary [data-testid="stMetricValue"] {font-size:1.25rem;}
      .st-key-result_summary [data-testid="stMetricLabel"] {font-size:.75rem;}
      .st-key-task_grid [data-testid="stMarkdownContainer"] p {font-size:.8rem;}

    }
    </style><a class="bench-skip" href="#main-content">Ir para o conteúdo</a>
<span id="main-content"></span>''', unsafe_allow_html=True)


def workflow_step(current):
    labels = ['Preparar missão', 'Registrar resultado', 'Revisar e finalizar']
    parts = [f'<strong aria-current="step">{i}. {label}</strong>' if i == current
             else f'<span>{i}. {label}</span>' for i, label in enumerate(labels, 1)]
    st.markdown('<nav class="bench-steps" aria-label="Etapas do teste">' + ''.join(parts) + '</nav>',
                unsafe_allow_html=True)
