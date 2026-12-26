#include "UiText.h"

#include <unordered_map>

namespace ots {
namespace {

struct Entry {
    const char* key;
    const char* en;
    const char* ja;
};

// Keep the wording plain: one term for the feature (補正 / correction), ロスト for lost tracking.
const Entry kEntries[] = {
    // menu and page titles
    {"lang", "en", "ja"},
    {"navMain", "Correction", "補正"},
    {"navDevices", "Devices", "デバイス"},
    {"navBody", "Body model", "身体モデル"},
    {"navRecovery", "Recovery", "復帰の動作"},
    {"navDisplay", "Display", "表示"},
    {"navRecording", "Recording", "レコーディング"},
    {"navAbout", "About", "情報"},
    {"driverOk", "Driver connected", "ドライバ 接続済み"},
    {"warnNoVr", "SteamVR is not running", "SteamVR 未起動"},
    {"warnNoDriver", "Driver not connected", "ドライバ 未接続"},
    // correction
    {"correction", "Correction", "補正"},
    {"statTargets", "{0} / {1} devices", "対象 {0} / {1} 台"},
    {"statHolding", "Correcting {0}", "補正中 {0} 台"},
    {"statSession", "{0} corrections", "累計 {0} 回"},
    {"laneTitle", "Last 20 s", "直近 20 秒"},
    {"legendOut", "Corrected", "補正後"},
    {"legendRaw", "Raw", "生の値"},
    {"lanesEmpty", "No devices to show yet.", "表示できるデバイスがまだありません。"},
    {"lanesNoTrace", "The graph needs the updated driver.", "グラフの表示には新しいドライバが必要です。"},
    {"map", "Map", "マップ"},
    {"mapTop", "Top", "上"},
    {"mapSide", "Side", "横"},
    {"mapReset", "Reset view", "視点を戻す"},
    {"toolOrbit", "Rotate", "回転"},
    {"toolPan", "Move", "移動"},
    {"stTracking", "Tracking", "追跡中"},
    {"stHold", "Correcting", "補正中"},
    {"stVerify", "Checking return", "復帰を確認中"},
    {"stReturn", "Returning", "復帰中"},
    {"stLost", "Lost", "ロスト"},
    {"notTarget", "Not corrected", "対象外"},
    {"notLighthouse", "Not Lighthouse", "Lighthouse 以外"},
    {"rawPos", "Raw position", "生の位置"},
    {"baseStation", "Base station", "ベースステーション"},
    {"log", "Log", "ログ"},
    {"logFilterBtn", "Filter", "絞り込み"},
    {"logDriver", "Lighthouse driver", "Lighthouse ドライバ"},
    {"logOts", "Stabilizer driver", "Stabilizer ドライバ"},
    {"logFilter", "Correction changes", "補正の状態の変化"},
    {"logUi", "Actions in this window", "この画面での操作"},
    {"logSuspect", "Checking the signal", "信号を確認中"},
    {"logHold", "Correction started", "補正を開始"},
    {"logVerify", "Tracking resumed, checking", "追跡が再開、復帰を確認中"},
    {"logReturn", "Returning", "復帰中"},
    {"logTracking", "Back to tracking", "追跡に復帰"},
    {"whyResult", "(lost)", "（ロスト）"},
    {"whyStopped", "(no data)", "（データ停止）"},
    {"whyBody", "(away from the body)", "（体から離れた値）"},
    {"whyAgain", "(lost again)", "（再びロスト）"},
    // where a device is worn
    {"partHmd", "HMD", "HMD"},
    {"partLeftHand", "Left hand", "左手"},
    {"partRightHand", "Right hand", "右手"},
    {"partWaist", "Waist", "腰"},
    {"partLeftFoot", "Left foot", "左足"},
    {"partRightFoot", "Right foot", "右足"},
    {"partChest", "Chest", "胸"},
    {"partLeftKnee", "Left knee", "左ひざ"},
    {"partRightKnee", "Right knee", "右ひざ"},
    {"partLeftElbow", "Left elbow", "左ひじ"},
    {"partRightElbow", "Right elbow", "右ひじ"},
    {"partLeftShoulder", "Left shoulder", "左肩"},
    {"partRightShoulder", "Right shoulder", "右肩"},
    // devices
    {"devices", "Devices", "デバイス"},
    {"colDevice", "Device", "デバイス"},
    {"colCorrect", "Correct", "補正"},
    {"colBattery", "Battery", "電池"},
    {"colState", "State", "状態"},
    {"colDrift", "Drift (cm)", "ずれ (cm)"},
    {"colHolds", "Corrections", "補正回数"},
    {"colSerial", "Serial", "シリアル"},
    {"colChannel", "Channel", "チャンネル"},
    {"colHeight", "Height", "高さ"},
    {"colTilt", "Tilt", "下向き"},
    {"allowHmd", "Also correct the HMD", "HMD も補正する"},
    {"allowHmdWarn", "The view may move unexpectedly and cause VR sickness.", "視界が予期せず動き、VR 酔いにつながるおそれがあります。"},
    {"baseStations", "Base stations", "ベースステーション"},
    {"bsSeen", "Seen", "認識中"},
    {"bsUnseen", "Not seen", "見えていない"},
    // body model
    {"groupModel", "While a device is lost", "ロスト中の補完"},
    {"handToggle", "Keep hands with the shoulders", "手を肩に追従させる"},
    {"bodyToggle", "Estimate waist and feet from the body", "腰と足を体から推定する"},
    {"outlierToggle", "Correct positions away from the body", "体から離れた値を補正する"},
    {"imuToggle", "Keep rotating with the IMU", "IMU で回転を続ける"},
    {"headNeeded", "Choose the reference HMD", "基準の HMD を選んでください"},
    {"handRolesNeeded", "Waiting for controllers", "コントローラー待ち"},
    {"partsNeeded", "No waist or foot tracker", "腰・足のトラッカーなし"},
    {"readyCount", "{0} ready", "準備完了 {0} 台"},
    {"estimating", "Estimating", "推定中"},
    {"learning", "Learning", "学習中"},
    {"learned", "Learned ({0} cm)", "学習済み（{0} cm）"},
    {"outlierCount", "{0} corrected", "補正 {0} 回"},
    {"imuLearning", "Learning on {0}: move them a little", "学習中 {0} 台（少し動かしてください）"},
    {"imuFailed", "Cannot read {0}", "読み取り失敗 {0} 台"},
    {"groupParts", "Worn on", "装着位置"},
    {"refHmd", "Reference HMD", "基準の HMD"},
    {"automatic", "Automatic", "自動"},
    {"automaticIs", "Automatic ({0})", "自動（{0}）"},
    {"unset", "Not set", "未設定"},
    {"groupModelView", "Show the body model", "体モデルの表示"},
    {"modelOnMap", "On the map", "マップに表示"},
    {"modelInVr", "In VR", "VR 空間に表示"},
    // recovery
    {"groupJitter", "Small shakes", "小刻みな揺れ"},
    {"groupLoss", "After tracking loss", "ロストからの復帰"},
    {"groupWarp", "Warps (sudden jumps)", "ワープ（瞬間移動）"},
    {"pSmoothing", "Jitter smoothing", "ジッター補正"},
    {"pProbation", "Wait after a reset", "リセット後に復帰を待つ時間"},
    {"pShortProbation", "Wait after a short loss", "短いロスト後に復帰を待つ時間"},
    {"pBlend", "Time to return", "元の位置へ戻る時間"},
    {"pStepLimit", "Warp distance", "ワープとみなす距離"},
    {"pStepBlend", "Warp smoothing time", "ワープをならす時間"},
    {"sec", "{0} s", "{0} 秒"},
    {"resetDefaults", "Reset to defaults", "既定値に戻す"},
    // display
    {"language", "Language", "言語"},
    {"theme", "Color theme", "カラーテーマ"},
    {"desktopWindow", "Show a window on the desktop", "デスクトップにウィンドウを表示"},
    // recording and about
    {"recordNote", "Saves device positions and logs to a file, for investigating problems.", "不具合の調査用に、デバイスの位置とログをファイルに保存します。"},
    {"recordStart", "Start recording", "レコーディング開始"},
    {"recordStop", "Stop recording", "レコーディング停止"},
    {"addMarker", "Add marker", "マーカーを追加"},
    {"recordOn", "Recording", "レコーディング中"},
    {"recordOff", "Stopped", "停止中"},
    {"recordFailed", "Could not write the file", "ファイルに書き込めませんでした"},
    {"recordFile", "File", "ファイル"},
    {"savedTo", "Settings file", "設定ファイル"},
    {"madeBy", "Made by", "制作"},
    {"creator", "kuroha", "くろ～は（kuroha）"},
    // toasts and log lines written by the UI
    {"toastFilterOn", "Correction turned on", "補正をオンにしました"},
    {"toastFilterOff", "Correction turned off", "補正をオフにしました"},
    {"toastDeviceOn", "Correcting {0}", "{0} を補正します"},
    {"toastDeviceOff", "Not correcting {0}", "{0} を補正しません"},
    {"toastOn", "{0}: on", "{0}：オン"},
    {"toastOff", "{0}: off", "{0}：オフ"},
    {"toastDefaults", "Settings reset to defaults", "設定を既定値に戻しました"},
    {"toastRecStart", "Recording started", "レコーディングを開始しました"},
    {"toastRecStop", "Recording stopped", "レコーディングを停止しました"},
    {"toastMarker", "Marker added", "マーカーを追加しました"},
    {"toastSaveFailed", "Could not save settings", "設定を保存できませんでした"},
};

using Table = std::unordered_map<std::string, std::string>;

const Table& GetTable(const std::string& lang) {
    static const auto build = [](bool ja) {
        Table t;
        for (const Entry& e : kEntries) t[e.key] = ja ? e.ja : e.en;
        return t;
    };
    static const Table en = build(false), ja = build(true);
    return lang == "ja" ? ja : en;
}

std::string XmlEscape(const std::string& s) {
    std::string o;
    for (char c : s) {
        switch (c) {
        case '&': o += "&amp;"; break;
        case '<': o += "&lt;"; break;
        case '>': o += "&gt;"; break;
        case '"': o += "&quot;"; break;
        default: o += c;
        }
    }
    return o;
}

} // namespace

const std::string& Text(const std::string& lang, const std::string& key) {
    const Table& t = GetTable(lang);
    auto it = t.find(key);
    if (it != t.end()) return it->second;
    static thread_local std::string missing;
    missing = key;
    return missing;
}

std::string Fmt(const std::string& lang, const std::string& key, const std::string& a0, const std::string& a1) {
    std::string s = Text(lang, key);
    for (auto [token, value] : {std::pair<const char*, const std::string*>{"{0}", &a0}, {"{1}", &a1}})
        for (size_t p; (p = s.find(token)) != std::string::npos;) s.replace(p, 3, *value);
    return s;
}

std::string TranslateRml(const std::string& rml, const std::string& lang) {
    std::string out;
    out.reserve(rml.size() + rml.size() / 4);
    size_t i = 0;
    while (i < rml.size()) {
        const size_t open = rml.find("{%", i);
        if (open == std::string::npos) break;
        const size_t close = rml.find("%}", open + 2);
        if (close == std::string::npos) break;
        out.append(rml, i, open - i);
        out += XmlEscape(Text(lang, rml.substr(open + 2, close - open - 2)));
        i = close + 2;
    }
    out.append(rml, i, std::string::npos);
    return out;
}

} // namespace ots
