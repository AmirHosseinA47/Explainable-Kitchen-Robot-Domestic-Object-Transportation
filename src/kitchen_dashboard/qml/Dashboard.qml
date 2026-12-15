import QtQuick 2.12
import QtQuick.Controls 2.12
import QtQuick.Layouts 1.12

Item {
    id: root
    width: 1080
    height: 760

    property bool darkTheme: dashboardModel.theme === "dark"
    property bool rtl: dashboardModel.language === "ar" || dashboardModel.language === "fa"
    property alias colors: palette
    property bool phone: width < 600
    property bool tablet: width >= 600 && width < 1024
    property bool showingSamples: dashboardModel.previewSamples && !dashboardModel.hasEvents
    property string readmeCopyFeedback: ""
    property date now: new Date()
    property string localeName: dashboardModel.language === "de" ? "de_DE"
                                : dashboardModel.language === "ar" ? "ar_EG"
                                : dashboardModel.language === "fa" ? "fa_IR" : "en_US"
    property var languages: ["English", "Deutsch", "العربية", "فارسی"]
    property var pageItems: [
        { key: "overview", icon: "◉" },
        { key: "explanations", icon: "◎" },
        { key: "history", icon: "≡" },
        { key: "projectSummary", icon: "▣" },
        { key: "settings", icon: "⚙" }
    ]
    property var textCatalog: ({
        en: ({
            product: "XCPS",
            subtitle: "Explainable Robot Control Center",
            connected: "Connected",
            unavailable: "Unavailable",
            localTime: "Local time",
            overview: "Overview",
            explanations: "Explanations",
            history: "Execution history",
            projectSummary: "Project summary",
            settings: "Settings",
            welcome: "Welcome",
            welcomeIntro: "Your explainable robotics workspace, at a glance.",
            overviewIntro: "A clear record of what the robot reported.",
            projectTitle: "Explainable Kitchen Robot",
            projectDescription: "A ROS 2 and Gazebo simulation of a PR2 moving kitchen objects between the counter and island. Skill results and explanation events report robot activity and supporting facts.",
            projectPurpose: "Project objective",
            projectPurposeText: "Explore how robot explanations can help people understand its behaviour and judge it with appropriate trust.",
            scenarios: "Scenarios",
            setScenario: "Set the table: take the milk out of the fridge and the cereal and a bowl out of drawers, and carry them to the island.",
            cleanScenario: "Clear the table: the bowl goes into the sink, the milk back into the fridge and the cereal into its drawer.",
            twoPersonScenario: "Set the table for two: ask which breakfast, check the ingredients, explain any change and set two places.",
            copyReadme: "Copy the full README",
            copyReadmeHint: "Copy the project README to your clipboard.",
            readmeCopied: "README copied to clipboard.",
            readmeCopyFailed: "Could not copy the README. Check clipboard access.",
            readmeUnavailable: "The README could not be loaded.",
            navigateToPage: "Navigate to page",
            totalEvents: "Retained events",
            successfulEvents: "Successful",
            failedEvents: "Failed",
            latestAction: "Latest completed action",
            noCompletedAction: "No completed action reported yet.",
            latestExplanation: "Latest explanation",
            noExplanation: "No explanation has been received yet.",
            currentAction: "Action in progress",
            notReported: "Live action progress is not reported by this topic.",
            simulationTime: "Simulation time",
            simulationTimeUnavailable: "Unavailable from the current data.",
            whatHappened: "What happened?",
            whyReported: "Why did it happen?",
            result: "Reported result",
            evidence: "Available evidence",
            nextStep: "Operator next step",
            noCause: "No separate cause was provided. The robot's message is shown as reported.",
            evidenceTopic: "Skill results arrive from /kitchen_skills/events. Explanation events arrive from /kitchen/events with a rule, taxonomy label, simulation time and facts.",
            noRecommendation: "No operator recommendation was included in this event.",
            robotMessageOriginal: "Robot explanation (original wording)",
            reportedAt: "Event time",
            simulationTimeShort: "Sim.",
            explanationEvent: "Explanation event",
            eventId: "Event ID",
            rule: "Rule",
            taxonomy: "Taxonomy",
            facts: "Facts",
            explanationsOnly: "Explanations",
            resultNotApplicable: "No success or failure outcome is reported for this event.",
            success: "SUCCESS",
            failure: "NEEDS ATTENTION",
            completed: "Completed skill",
            originalSkillId: "Technical skill identifier",
            parameters: "Original parameters",
            technicalDetails: "Technical details",
            showDetails: "Show details",
            hideDetails: "Hide details",
            searchPlaceholder: "Search skills, messages, or parameters",
            filter: "Filter",
            allEvents: "All events",
            successfulOnly: "Successful",
            failedOnly: "Failed",
            clearHistory: "Clear history",
            confirmClearTitle: "Clear event history?",
            confirmClearText: "This removes the retained events from this dashboard only.",
            cancel: "Cancel",
            clear: "Clear",
            noEvents: "No events received yet.",
            noMatches: "No events match these filters.",
            noSkillResult: "No skill result to show yet.",
            sampleBanner: "PREVIEW SAMPLES: not data from the robot",
            sampleRecord: "Preview sample",
            sampleNote: "Local sample data is shown only because no live events have arrived. It is never published to ROS.",
            theme: "Theme",
            light: "Porcelain Light",
            dark: "Midnight Dark",
            switchTheme: "Switch theme",
            language: "Language",
            about: "Interface information",
            version: "Version",
            versionNumber: "0.1.0",
            interfaceInfo: "This dashboard presents skill results and explanation events. It does not control the robot or show live navigation.",
            untranslated: "Robot-generated explanations remain in their original language.",
            connectionWaiting: "Connected; waiting for skill results or explanation events.",
            connectionUnavailable: "No publisher is currently visible on the dashboard event topics.",
            dataPrivacy: "Data & Privacy",
            eventDataPrivacy: "Dashboard events",
            eventDataPrivacyText: "Skill events arrive on /kitchen_skills/events and explanations on /kitchen/events. Up to 100 combined events are kept in memory and removed when the app closes or you clear history.",
            localPreferencesPrivacy: "Local preferences",
            localPreferencesPrivacyText: "Theme and language preferences are stored locally using Qt settings.",
            networkPrivacy: "ROS 2 data flow",
            networkPrivacyText: "ROS 2/DDS carries events according to your deployment's network configuration. This dashboard implements no cloud analytics or upload.",
            privacyDisclaimer: "Technical information only; this is not a legal or compliance certification.",
            skill_navigate: "Navigate",
            skill_park_arms: "Park arms",
            skill_move_torso: "Move torso",
            skill_look_at: "Look at",
            skill_detect: "Detect object",
            skill_pick: "Pick object",
            skill_place: "Place object",
            skill_state: "Inspect state",
            skill_object_pose: "Read object pose"
        }),
        de: ({
            product: "XCPS",
            subtitle: "Erklärbare Roboter-Leitstelle",
            connected: "Verbunden",
            unavailable: "Nicht verfügbar",
            localTime: "Ortszeit",
            overview: "Übersicht",
            explanations: "Erklärungen",
            history: "Ausführungsverlauf",
            projectSummary: "Projektübersicht",
            settings: "Einstellungen",
            welcome: "Willkommen",
            welcomeIntro: "Ihre Leitstelle für erklärbare Robotik, kompakt im Überblick.",
            overviewIntro: "Ein klarer Überblick über die Rückmeldungen des Roboters.",
            projectTitle: "Erklärbarer Küchenroboter",
            projectDescription: "Eine ROS-2- und Gazebo-Simulation eines PR2, der Küchenobjekte zwischen Arbeitsfläche und Insel transportiert. Skill-Ergebnisse und Erklärungsereignisse zeigen Roboteraktivität und Fakten.",
            projectPurpose: "Projektziel",
            projectPurposeText: "Das Projekt untersucht, wie Robotererklärungen Menschen helfen können, das Verhalten zu verstehen und Vertrauen angemessen einzuschätzen.",
            scenarios: "Szenarien",
            setScenario: "Tisch decken: die Milch aus dem Kühlschrank, das Müsli und eine Schüssel aus den Schubladen holen und zur Insel bringen.",
            cleanScenario: "Tisch abräumen: die Schüssel in die Spüle, die Milch zurück in den Kühlschrank und das Müsli in seine Schublade.",
            twoPersonScenario: "Für zwei decken: nach dem Frühstück fragen, die Zutaten prüfen, jede Änderung erklären und zwei Plätze decken.",
            copyReadme: "Vollständige README kopieren",
            copyReadmeHint: "Kopiert die Projekt-README in die Zwischenablage.",
            readmeCopied: "README wurde in die Zwischenablage kopiert.",
            readmeCopyFailed: "README konnte nicht kopiert werden. Bitte Zwischenablage prüfen.",
            readmeUnavailable: "Die README konnte nicht geladen werden.",
            navigateToPage: "Zur Seite navigieren",
            totalEvents: "Gespeicherte Ereignisse",
            successfulEvents: "Erfolgreich",
            failedEvents: "Fehlgeschlagen",
            latestAction: "Letzte abgeschlossene Aktion",
            noCompletedAction: "Noch keine abgeschlossene Aktion gemeldet.",
            latestExplanation: "Letzte Erklärung",
            noExplanation: "Noch keine Erklärung empfangen.",
            currentAction: "Aktion in Bearbeitung",
            notReported: "Der Fortschritt laufender Aktionen wird über dieses Thema nicht gemeldet.",
            simulationTime: "Simulationszeit",
            simulationTimeUnavailable: "Mit den aktuellen Daten nicht verfügbar.",
            whatHappened: "Was ist passiert?",
            whyReported: "Warum ist es passiert?",
            result: "Gemeldetes Ergebnis",
            evidence: "Verfügbare Belege",
            nextStep: "Nächster Schritt für Bedienende",
            noCause: "Es wurde keine separate Ursache angegeben. Die Robotermeldung wird unverändert angezeigt.",
            evidenceTopic: "Skill-Ergebnisse kommen über /kitchen_skills/events. Erklärungsereignisse kommen über /kitchen/events mit Regel, Taxonomie, Simulationszeit und Fakten.",
            noRecommendation: "Dieses Ereignis enthält keine Empfehlung für Bedienende.",
            robotMessageOriginal: "Robotererklärung (Originaltext)",
            reportedAt: "Ereigniszeit",
            simulationTimeShort: "Sim.",
            explanationEvent: "Erklärungsereignis",
            eventId: "Ereignis-ID",
            rule: "Regel",
            taxonomy: "Taxonomie",
            facts: "Fakten",
            explanationsOnly: "Erklärungen",
            resultNotApplicable: "Für dieses Ereignis wird kein Erfolg oder Misserfolg gemeldet.",
            success: "ERFOLGREICH",
            failure: "ACHTUNG ERFORDERLICH",
            completed: "Abgeschlossener Skill",
            originalSkillId: "Technische Skill-Kennung",
            parameters: "Ursprüngliche Parameter",
            technicalDetails: "Technische Details",
            showDetails: "Details anzeigen",
            hideDetails: "Details ausblenden",
            searchPlaceholder: "Skills, Meldungen oder Parameter suchen",
            filter: "Filter",
            allEvents: "Alle Ereignisse",
            successfulOnly: "Erfolgreiche",
            failedOnly: "Fehlgeschlagene",
            clearHistory: "Verlauf löschen",
            confirmClearTitle: "Ereignisverlauf löschen?",
            confirmClearText: "Dadurch werden nur die gespeicherten Ereignisse dieses Dashboards gelöscht.",
            cancel: "Abbrechen",
            clear: "Löschen",
            noEvents: "Noch keine Ereignisse empfangen.",
            noMatches: "Keine Ereignisse entsprechen diesen Filtern.",
            noSkillResult: "Noch kein Skill-Ergebnis zum Anzeigen.",
            sampleBanner: "VORSCHAU: keine Roboterdaten",
            sampleRecord: "Beispiel für die Vorschau",
            sampleNote: "Lokale Beispieldaten werden nur angezeigt, solange keine Live-Ereignisse eingetroffen sind. Sie werden nicht über ROS veröffentlicht.",
            theme: "Darstellung",
            light: "Porzellan hell",
            dark: "Mitternacht dunkel",
            switchTheme: "Darstellung wechseln",
            language: "Sprache",
            about: "Informationen zur Oberfläche",
            version: "Version",
            versionNumber: "0.1.0",
            interfaceInfo: "Dieses Dashboard zeigt Skill-Ergebnisse und Erklärungsereignisse. Es steuert den Roboter nicht und zeigt keine Live-Navigation.",
            untranslated: "Vom Roboter erzeugte Erklärungen bleiben in ihrer Originalsprache.",
            connectionWaiting: "Verbunden; warte auf Skill-Ergebnisse oder Erklärungsereignisse.",
            connectionUnavailable: "Derzeit ist kein Publisher für die Dashboard-Ereignisthemen sichtbar.",
            dataPrivacy: "Daten & Datenschutz",
            eventDataPrivacy: "Dashboard-Ereignisse",
            eventDataPrivacyText: "Skill-Ereignisse kommen über /kitchen_skills/events und Erklärungen über /kitchen/events. Bis zu 100 kombinierte Einträge bleiben im Arbeitsspeicher und werden beim Beenden oder Löschen entfernt.",
            localPreferencesPrivacy: "Lokale Einstellungen",
            localPreferencesPrivacyText: "Design und Sprache werden lokal über die Qt-Einstellungen gespeichert.",
            networkPrivacy: "ROS-2-Datenfluss",
            networkPrivacyText: "ROS 2/DDS überträgt Ereignisse entsprechend Ihrer Netzwerkkonfiguration. Dieses Dashboard enthält keine Cloud-Analyse und keinen Upload.",
            privacyDisclaimer: "Technischer Hinweis, keine rechtliche Datenschutz- oder Compliance-Zusage.",
            skill_navigate: "Navigieren",
            skill_park_arms: "Arme parken",
            skill_move_torso: "Oberkörper bewegen",
            skill_look_at: "Ansehen",
            skill_detect: "Objekt erkennen",
            skill_pick: "Objekt aufnehmen",
            skill_place: "Objekt abstellen",
            skill_state: "Zustand prüfen",
            skill_object_pose: "Objektposition lesen"
        }),
        ar: ({
            product: "XCPS",
            subtitle: "مركز التحكم بالروبوت القابل للتفسير",
            connected: "متصل",
            unavailable: "غير متاح",
            localTime: "الوقت المحلي",
            overview: "نظرة عامة",
            explanations: "التفسيرات",
            history: "سجل التنفيذ",
            projectSummary: "ملخص المشروع",
            settings: "الإعدادات",
            welcome: "مرحباً",
            welcomeIntro: "مساحة عملك للروبوتات القابلة للتفسير، في لمحة.",
            overviewIntro: "سجل واضح لما أبلغ عنه الروبوت.",
            projectTitle: "روبوت المطبخ القابل للتفسير",
            projectDescription: "محاكاة باستخدام ROS 2 وGazebo لروبوت PR2 ينقل أغراض المطبخ بين سطح العمل والجزيرة. تعرض نتائج المهارات وأحداث التفسير نشاط الروبوت والحقائق الداعمة.",
            projectPurpose: "هدف المشروع",
            projectPurposeText: "دراسة كيف تساعد تفسيرات الروبوت الناس على فهم سلوكه وتقدير الثقة به على نحو مناسب.",
            scenarios: "السيناريوهات",
            setScenario: "ترتيب المائدة: إخراج الحليب من الثلاجة والحبوب ووعاء من الأدراج ونقلها إلى الجزيرة.",
            cleanScenario: "إخلاء المائدة: الوعاء إلى الحوض، والحليب إلى الثلاجة، والحبوب إلى درجها.",
            twoPersonScenario: "ترتيب المائدة لشخصين: السؤال عن الفطور، والتحقق من المكونات، وشرح أي تغيير، وتجهيز مكانين.",
            copyReadme: "نسخ ملف README كاملاً",
            copyReadmeHint: "نسخ ملف README الخاص بالمشروع إلى الحافظة.",
            readmeCopied: "تم نسخ README إلى الحافظة.",
            readmeCopyFailed: "تعذر نسخ README. تحقق من الوصول إلى الحافظة.",
            readmeUnavailable: "تعذر تحميل ملف README.",
            navigateToPage: "الانتقال إلى صفحة",
            totalEvents: "الأحداث المحفوظة",
            successfulEvents: "ناجحة",
            failedEvents: "فاشلة",
            latestAction: "آخر إجراء مكتمل",
            noCompletedAction: "لم يتم الإبلاغ عن إجراء مكتمل بعد.",
            latestExplanation: "آخر تفسير",
            noExplanation: "لم يتم استلام تفسير بعد.",
            currentAction: "الإجراء الجاري",
            notReported: "لا يعرض هذا الموضوع تقدم الإجراءات المباشرة.",
            simulationTime: "وقت المحاكاة",
            simulationTimeUnavailable: "غير متاح من البيانات الحالية.",
            whatHappened: "ماذا حدث؟",
            whyReported: "لماذا حدث؟",
            result: "النتيجة المبلّغ عنها",
            evidence: "الأدلة المتاحة",
            nextStep: "الخطوة التالية للمشغّل",
            noCause: "لم يتم تقديم سبب منفصل. تُعرض رسالة الروبوت كما وردت.",
            evidenceTopic: "تصل نتائج المهارات من /kitchen_skills/events، وتصل أحداث التفسير من /kitchen/events مع القاعدة والتصنيف ووقت المحاكاة والحقائق.",
            noRecommendation: "لا يتضمن هذا الحدث توصية للمشغّل.",
            robotMessageOriginal: "تفسير الروبوت (بالصياغة الأصلية)",
            reportedAt: "وقت الحدث",
            simulationTimeShort: "محاكاة",
            explanationEvent: "حدث تفسيري",
            eventId: "معرّف الحدث",
            rule: "القاعدة",
            taxonomy: "التصنيف",
            facts: "الحقائق",
            explanationsOnly: "التفسيرات",
            resultNotApplicable: "لا توجد نتيجة نجاح أو فشل مُبلّغ عنها لهذا الحدث.",
            success: "نجاح",
            failure: "يتطلب الانتباه",
            completed: "مهارة مكتملة",
            originalSkillId: "معرّف المهارة التقني",
            parameters: "المعاملات الأصلية",
            technicalDetails: "التفاصيل التقنية",
            showDetails: "عرض التفاصيل",
            hideDetails: "إخفاء التفاصيل",
            searchPlaceholder: "ابحث في المهارات أو الرسائل أو المعاملات",
            filter: "تصفية",
            allEvents: "كل الأحداث",
            successfulOnly: "الناجحة",
            failedOnly: "الفاشلة",
            clearHistory: "مسح السجل",
            confirmClearTitle: "هل تريد مسح سجل الأحداث؟",
            confirmClearText: "سيؤدي ذلك إلى إزالة الأحداث المحفوظة في لوحة المعلومات هذه فقط.",
            cancel: "إلغاء",
            clear: "مسح",
            noEvents: "لم يتم استلام أحداث بعد.",
            noMatches: "لا توجد أحداث تطابق عوامل التصفية.",
            noSkillResult: "لا توجد نتيجة مهارة لعرضها بعد.",
            sampleBanner: "معاينة: ليست بيانات من الروبوت",
            sampleRecord: "مثال للمعاينة",
            sampleNote: "تُعرض بيانات محلية تجريبية فقط لعدم وصول أحداث مباشرة. لا يتم نشرها عبر ROS.",
            theme: "السمة",
            light: "فاتح خزفي",
            dark: "داكن منتصف الليل",
            switchTheme: "تبديل السمة",
            language: "اللغة",
            about: "معلومات الواجهة",
            version: "الإصدار",
            versionNumber: "0.1.0",
            interfaceInfo: "تعرض لوحة المعلومات نتائج المهارات وأحداث التفسير. لا تتحكم بالروبوت ولا تعرض الملاحة المباشرة.",
            untranslated: "تبقى تفسيرات الروبوت باللغة الأصلية.",
            connectionWaiting: "متصل؛ بانتظار نتائج المهارات أو أحداث التفسير.",
            connectionUnavailable: "لا يوجد ناشر ظاهر حالياً لموضوعات أحداث لوحة المعلومات.",
            dataPrivacy: "البيانات والخصوصية",
            eventDataPrivacy: "أحداث لوحة المعلومات",
            eventDataPrivacyText: "تصل أحداث المهارات عبر /kitchen_skills/events وأحداث التفسير عبر /kitchen/events. يُحتفظ بما يصل إلى 100 حدث مجتمعاً في الذاكرة ثم تُحذف عند إغلاق التطبيق أو مسح السجل.",
            localPreferencesPrivacy: "التفضيلات المحلية",
            localPreferencesPrivacyText: "تُحفظ إعدادات السمة واللغة محلياً باستخدام إعدادات Qt.",
            networkPrivacy: "تدفق بيانات ROS 2",
            networkPrivacyText: "ينقل ROS 2/DDS الأحداث وفق إعدادات الشبكة في النشر. لا يتضمن هذا التطبيق تحليلات سحابية أو رفعاً للبيانات.",
            privacyDisclaimer: "معلومات تقنية فقط؛ وليست اعتماداً قانونياً أو ضماناً للامتثال.",
            skill_navigate: "التنقل",
            skill_park_arms: "إيقاف الذراعين",
            skill_move_torso: "تحريك الجذع",
            skill_look_at: "النظر إلى",
            skill_detect: "اكتشاف جسم",
            skill_pick: "التقاط جسم",
            skill_place: "وضع جسم",
            skill_state: "فحص الحالة",
            skill_object_pose: "قراءة موضع الجسم"
        }),
        fa: ({
            product: "XCPS",
            subtitle: "مرکز کنترل ربات توضیح‌پذیر",
            connected: "متصل",
            unavailable: "در دسترس نیست",
            localTime: "زمان محلی",
            overview: "نمای کلی",
            explanations: "توضیحات",
            history: "تاریخچه اجرا",
            projectSummary: "خلاصهٔ پروژه",
            settings: "تنظیمات",
            welcome: "خوش آمدید",
            welcomeIntro: "نمایی سریع از محیط رباتیک توضیح‌پذیر شما.",
            overviewIntro: "گزارشی روشن از آنچه ربات اعلام کرده است.",
            projectTitle: "ربات آشپزخانهٔ توضیح‌پذیر",
            projectDescription: "شبیه‌سازی ROS 2 و Gazebo از ربات PR2 که اشیای آشپزخانه را میان پیشخوان و جزیره جابه‌جا می‌کند. نتایج مهارت و رویدادهای توضیحی فعالیت ربات و واقعیت‌های مرتبط را نشان می‌دهند.",
            projectPurpose: "هدف پروژه",
            projectPurposeText: "بررسی اینکه توضیحات ربات چگونه به افراد کمک می‌کند رفتارش را بفهمند و اعتماد مناسبی به آن داشته باشند.",
            scenarios: "سناریوها",
            setScenario: "چیدن میز: بیرون آوردن شیر از یخچال و غلات و کاسه از کشوها و بردن آن‌ها به جزیره.",
            cleanScenario: "جمع‌کردن میز: کاسه به سینک، شیر به یخچال و غلات به کشوی خودش.",
            twoPersonScenario: "چیدن میز برای دو نفر: پرسیدن صبحانه، بررسی مواد، توضیح هر تغییر و چیدن دو جا.",
            copyReadme: "کپی کامل README",
            copyReadmeHint: "فایل README پروژه را در کلیپ‌بورد کپی می‌کند.",
            readmeCopied: "README در کلیپ‌بورد کپی شد.",
            readmeCopyFailed: "کپی README انجام نشد. دسترسی به کلیپ‌بورد را بررسی کنید.",
            readmeUnavailable: "بارگذاری README ممکن نشد.",
            navigateToPage: "رفتن به صفحه",
            totalEvents: "رویدادهای نگه‌داری‌شده",
            successfulEvents: "موفق",
            failedEvents: "ناموفق",
            latestAction: "آخرین کنش تکمیل‌شده",
            noCompletedAction: "هنوز کنش تکمیل‌شده‌ای گزارش نشده است.",
            latestExplanation: "آخرین توضیح",
            noExplanation: "هنوز توضیحی دریافت نشده است.",
            currentAction: "کنش در حال اجرا",
            notReported: "این موضوع، پیشرفت زندهٔ کنش‌ها را گزارش نمی‌کند.",
            simulationTime: "زمان شبیه‌سازی",
            simulationTimeUnavailable: "از داده‌های فعلی در دسترس نیست.",
            whatHappened: "چه اتفاقی افتاد؟",
            whyReported: "چرا اتفاق افتاد؟",
            result: "نتیجهٔ گزارش‌شده",
            evidence: "شواهد موجود",
            nextStep: "گام بعدی اپراتور",
            noCause: "علت جداگانه‌ای ارائه نشده است. پیام ربات بدون تغییر نمایش داده می‌شود.",
            evidenceTopic: "نتایج مهارت از /kitchen_skills/events و رویدادهای توضیحی از /kitchen/events می‌آیند؛ رویداد توضیحی شامل قاعده، رده‌بندی، زمان شبیه‌سازی و واقعیت‌هاست.",
            noRecommendation: "این رویداد پیشنهادی برای اپراتور ندارد.",
            robotMessageOriginal: "توضیح ربات (متن اصلی)",
            reportedAt: "زمان رویداد",
            simulationTimeShort: "شبیه‌سازی",
            explanationEvent: "رویداد توضیحی",
            eventId: "شناسهٔ رویداد",
            rule: "قاعده",
            taxonomy: "رده‌بندی",
            facts: "واقعیت‌ها",
            explanationsOnly: "توضیحات",
            resultNotApplicable: "برای این رویداد نتیجهٔ موفقیت یا شکست گزارش نمی‌شود.",
            success: "موفق",
            failure: "نیازمند توجه",
            completed: "مهارت تکمیل‌شده",
            originalSkillId: "شناسهٔ فنی مهارت",
            parameters: "پارامترهای اصلی",
            technicalDetails: "جزئیات فنی",
            showDetails: "نمایش جزئیات",
            hideDetails: "پنهان‌کردن جزئیات",
            searchPlaceholder: "جست‌وجو در مهارت‌ها، پیام‌ها یا پارامترها",
            filter: "فیلتر",
            allEvents: "همهٔ رویدادها",
            successfulOnly: "موفق",
            failedOnly: "ناموفق",
            clearHistory: "پاک‌کردن تاریخچه",
            confirmClearTitle: "تاریخچهٔ رویدادها پاک شود؟",
            confirmClearText: "فقط رویدادهای نگه‌داری‌شده در این داشبورد حذف می‌شوند.",
            cancel: "لغو",
            clear: "پاک‌کردن",
            noEvents: "هنوز رویدادی دریافت نشده است.",
            noMatches: "رویدادی با این فیلترها پیدا نشد.",
            noSkillResult: "هنوز نتیجهٔ مهارتی برای نمایش وجود ندارد.",
            sampleBanner: "پیش‌نمایش: دادهٔ ربات نیست",
            sampleRecord: "نمونهٔ پیش‌نمایش",
            sampleNote: "چون رویداد زنده‌ای نرسیده، فقط دادهٔ محلی نمونه نمایش داده می‌شود. این داده از طریق ROS منتشر نمی‌شود.",
            theme: "پوسته",
            light: "روشن چینی",
            dark: "تیرهٔ نیمه‌شب",
            switchTheme: "تغییر پوسته",
            language: "زبان",
            about: "اطلاعات رابط",
            version: "نسخه",
            versionNumber: "0.1.0",
            interfaceInfo: "این داشبورد نتایج مهارت و رویدادهای توضیحی را نمایش می‌دهد. ربات را کنترل نمی‌کند و ناوبری زنده را نشان نمی‌دهد.",
            untranslated: "توضیحات تولیدشده توسط ربات به زبان اصلی خود باقی می‌مانند.",
            connectionWaiting: "متصل؛ در انتظار نتیجهٔ مهارت یا رویداد توضیحی.",
            connectionUnavailable: "ناشری برای موضوعات رویداد داشبورد دیده نمی‌شود.",
            dataPrivacy: "داده‌ها و حریم خصوصی",
            eventDataPrivacy: "رویدادهای داشبورد",
            eventDataPrivacyText: "رویدادهای مهارت از /kitchen_skills/events و رویدادهای توضیحی از /kitchen/events دریافت می‌شوند. حداکثر ۱۰۰ رویداد در حافظه می‌مانند و با بستن برنامه یا پاک‌کردن تاریخچه حذف می‌شوند.",
            localPreferencesPrivacy: "تنظیمات محلی",
            localPreferencesPrivacyText: "تنظیمات پوسته و زبان با تنظیمات Qt به‌صورت محلی ذخیره می‌شوند.",
            networkPrivacy: "جریان دادهٔ ROS 2",
            networkPrivacyText: "انتقال رویدادها در ROS 2/DDS به پیکربندی شبکهٔ استقرار بستگی دارد. این داشبورد تحلیل ابری یا بارگذاری داده ندارد.",
            privacyDisclaimer: "این فقط اطلاعات فنی است و گواهی حقوقی یا تضمین انطباق محسوب نمی‌شود.",
            skill_navigate: "ناوبری",
            skill_park_arms: "پارک‌کردن بازوها",
            skill_move_torso: "حرکت تنه",
            skill_look_at: "نگاه به",
            skill_detect: "تشخیص شیء",
            skill_pick: "برداشتن شیء",
            skill_place: "گذاشتن شیء",
            skill_state: "بررسی وضعیت",
            skill_object_pose: "خواندن موقعیت شیء"
        })
    })

    property var metricCards: [
        {
            label: translate("totalEvents"),
            value: showingSamples ? sampleEvents.count : dashboardModel.eventCount,
            accent: palette.primary
        },
        {
            label: translate("successfulEvents"),
            value: showingSamples ? 2 : dashboardModel.successCount,
            accent: palette.success
        },
        {
            label: translate("failedEvents"),
            value: showingSamples ? 1 : dashboardModel.failureCount,
            accent: palette.error
        },
        {
            label: translate("currentAction"),
            value: "-",
            accent: palette.warning
        }
    ]

    function translate(key) {
        var languageText = textCatalog[dashboardModel.language] || textCatalog.en
        return languageText[key] || textCatalog.en[key] || key
    }

    function skillName(skill) {
        var key = "skill_" + skill
        var languageText = textCatalog[dashboardModel.language] || textCatalog.en
        return languageText[key] || skill.replace(/_/g, " ")
    }

    function languageIndex() {
        if (dashboardModel.language === "de")
            return 1
        if (dashboardModel.language === "ar")
            return 2
        if (dashboardModel.language === "fa")
            return 3
        return 0
    }

    function setLanguageFromIndex(index) {
        dashboardModel.language = ["en", "de", "ar", "fa"][index] || "en"
    }

    function sampleMatchesCurrentFilter(sampleSuccess, sampleSkill, sampleParams, sampleMessage,
                                         sampleKind, sampleTaxonomy, sampleEventId) {
        var matchesFilter = dashboardModel.filter === "all"
                || (dashboardModel.filter === "success" && sampleSuccess)
                || (dashboardModel.filter === "failure" && !sampleSuccess)
                || (dashboardModel.filter === "explanation" && sampleKind === "explanation")
        var query = dashboardModel.searchQuery.toLowerCase().trim()
        var searchable = (sampleSkill + " " + sampleParams + " " + sampleMessage + " "
                          + sampleTaxonomy + " " + sampleEventId).toLowerCase()
        return matchesFilter && (query.length === 0 || searchable.indexOf(query) !== -1)
    }

    function localDate() {
        return now.toLocaleDateString(Qt.locale(localeName), Locale.LongFormat)
    }

    function visibleLatestSkill() {
        return showingSamples ? sampleEvents.get(0).skill : dashboardModel.latestSkill
    }

    function visibleLatestTime() {
        if (showingSamples)
            return sampleEvents.get(0).eventTime
        return dashboardModel.latestSimulationTime
                ? translate("simulationTimeShort") + " " + dashboardModel.latestTime + " s"
                : dashboardModel.latestTime
    }

    function visibleLatestMessage() {
        return showingSamples ? sampleEvents.get(0).message : dashboardModel.latestMessage
    }

    function visibleLatestSuccess() {
        return showingSamples ? sampleEvents.get(0).success : dashboardModel.latestSuccess
    }

    function visibleLatestIsExplanation() {
        return !showingSamples && dashboardModel.latestIsExplanation
    }

    function visibleLatestHasOutcome() {
        return showingSamples ? sampleEvents.get(0).hasOutcome : dashboardModel.latestHasOutcome
    }

    function visibleLatestTaxonomy() {
        return showingSamples ? sampleEvents.get(0).taxonomyLeaf
                              : dashboardModel.latestTaxonomyLeaf || dashboardModel.latestSkill
    }

    function visibleLatestEventId() {
        return showingSamples ? sampleEvents.get(0).eventId : dashboardModel.latestEventId
    }

    LayoutMirroring.enabled: rtl
    LayoutMirroring.childrenInherit: true

    QtObject {
        id: palette
        property color background: root.darkTheme ? "#0B1120" : "#F5F7FA"
        property color surface: root.darkTheme ? "#151E2E" : "#FFFFFF"
        property color secondarySurface: root.darkTheme ? "#1E293B" : "#F1F5F9"
        property color primary: root.darkTheme ? "#818CF8" : "#4F46E5"
        property color primaryText: root.darkTheme ? "#F1F5F9" : "#172033"
        property color secondaryText: root.darkTheme ? "#94A3B8" : "#64748B"
        property color border: root.darkTheme ? "#334155" : "#E2E8F0"
        property color success: root.darkTheme ? "#34D399" : "#047857"
        property color warning: root.darkTheme ? "#FBBF24" : "#B45309"
        property color error: root.darkTheme ? "#FB7185" : "#B91C1C"
        property color focus: root.darkTheme ? "#A5B4FC" : "#3730A3"
    }

    ListModel {
        id: sampleEvents
        ListElement {
            eventTime: "14:32:18"
            skill: "place"
            params: "{\"object\":\"bowl\",\"target\":\"island\"}"
            success: true
            message: "The bowl was placed on the island because the target location was clear and within reach."
            sample: true
            hasOutcome: true
            eventKind: "skill"
            taxonomyLeaf: ""
            eventId: ""
            simulationTime: false
        }
        ListElement {
            eventTime: "14:31:42"
            skill: "navigate"
            params: "{\"to\":\"island\"}"
            success: true
            message: "Navigation to the island completed."
            sample: true
            hasOutcome: true
            eventKind: "skill"
            taxonomyLeaf: ""
            eventId: ""
            simulationTime: false
        }
        ListElement {
            eventTime: "14:29:06"
            skill: "detect"
            params: "{\"object\":\"milk\"}"
            success: false
            message: "The milk was not detected in the camera view."
            sample: true
            hasOutcome: true
            eventKind: "skill"
            taxonomyLeaf: ""
            eventId: ""
            simulationTime: false
        }
    }

    Timer {
        interval: 1000
        repeat: true
        running: true
        onTriggered: root.now = new Date()
    }

    Timer {
        id: readmeCopyFeedbackTimer
        interval: 3000
        onTriggered: root.readmeCopyFeedback = ""
    }

    Rectangle {
        anchors.fill: parent
        color: palette.background
    }

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        RowLayout {
            id: header
            Layout.fillWidth: true
            Layout.preferredHeight: root.phone ? 68 : 78
            Layout.leftMargin: root.phone ? 12 : 24
            Layout.rightMargin: root.phone ? 12 : 24
            spacing: root.phone ? 8 : 16

            ColumnLayout {
                Layout.fillWidth: true
                Layout.minimumWidth: 60
                spacing: 2

                Text {
                    text: root.translate("product")
                    color: palette.primaryText
                    font.pixelSize: root.phone ? 17 : 21
                    font.bold: true
                    Layout.fillWidth: true
                    elide: Text.ElideRight
                    Accessible.name: root.translate("product")
                }
                Text {
                    text: root.translate("subtitle")
                    color: palette.secondaryText
                    font.pixelSize: 12
                    visible: !root.phone
                    Layout.fillWidth: true
                    elide: Text.ElideRight
                }
            }

            Rectangle {
                Layout.preferredWidth: root.phone ? 102 : 126
                Layout.preferredHeight: 34
                radius: 17
                color: dashboardModel.connected
                       ? (root.darkTheme ? "#123A31" : "#E6F5EE")
                       : (root.darkTheme ? "#433216" : "#FFF3DF")
                Accessible.name: dashboardModel.connected
                                 ? root.translate("connected")
                                 : root.translate("unavailable")

                RowLayout {
                    anchors.centerIn: parent
                    spacing: 6
                    Text {
                        text: dashboardModel.connected ? "●" : "○"
                        color: dashboardModel.connected ? palette.success : palette.warning
                        font.pixelSize: 12
                        Accessible.ignored: true
                    }
                    Text {
                        text: dashboardModel.connected
                              ? root.translate("connected") : root.translate("unavailable")
                        color: dashboardModel.connected ? palette.success : palette.warning
                        font.pixelSize: 11
                        font.bold: true
                    }
                }
            }

            ColumnLayout {
                Layout.preferredWidth: root.phone ? 78 : 132
                spacing: 1
                Text {
                    text: root.translate("localTime")
                    color: palette.secondaryText
                    font.pixelSize: 10
                    visible: !root.phone
                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                    Layout.fillWidth: true
                }
                Text {
                    text: Qt.formatTime(root.now, "HH:mm:ss")
                    color: palette.primaryText
                    font.pixelSize: 13
                    font.bold: true
                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                    Layout.fillWidth: true
                    LayoutMirroring.enabled: false
                }
                Text {
                    text: root.localDate()
                    color: palette.secondaryText
                    font.pixelSize: 10
                    elide: Text.ElideLeft
                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                    Layout.fillWidth: true
                    visible: !root.phone
                }
            }

            ToolButton {
                id: themeToggleButton
                visible: !root.phone
                text: dashboardModel.theme === "light" ? "◐" : "☼"
                Accessible.name: root.translate("switchTheme")
                ToolTip.visible: hovered
                ToolTip.text: root.translate("switchTheme")
                onClicked: dashboardModel.theme = dashboardModel.theme === "light" ? "dark" : "light"
                contentItem: Text {
                    text: themeToggleButton.text
                    color: palette.primaryText
                    font.pixelSize: 19
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
                background: Rectangle {
                    color: themeToggleButton.visualFocus ? palette.secondarySurface : "transparent"
                    radius: 8
                    border.color: themeToggleButton.visualFocus ? palette.focus : "transparent"
                }
            }

            ComboBox {
                id: headerLanguage
                visible: root.width >= 1024
                Layout.preferredWidth: 124
                model: root.languages
                currentIndex: root.languageIndex()
                Accessible.name: root.translate("language")
                onActivated: root.setLanguageFromIndex(index)
            }
        }

        RowLayout {
            id: tabletNavigation
            visible: root.tablet
            Layout.fillWidth: true
            Layout.preferredHeight: 54
            Layout.leftMargin: 16
            Layout.rightMargin: 16
            spacing: 8

            Repeater {
                model: root.pageItems
                delegate: Button {
                    id: tabletPageButton
                    Layout.fillWidth: true
                    text: modelData.icon + "  " + root.translate(modelData.key)
                    checkable: true
                    checked: root.currentPage === index
                    Accessible.name: root.translate(modelData.key)
                    onClicked: root.currentPage = index
                    background: Rectangle {
                        radius: 8
                        color: tabletPageButton.checked ? root.colors.secondarySurface : "transparent"
                        border.color: tabletPageButton.visualFocus ? root.colors.focus : "transparent"
                    }
                    contentItem: Text {
                        text: tabletPageButton.text
                        color: tabletPageButton.checked ? root.colors.primary : root.colors.secondaryText
                        font.pixelSize: 13
                        font.bold: tabletPageButton.checked
                        horizontalAlignment: Text.AlignHCenter
                        verticalAlignment: Text.AlignVCenter
                        elide: Text.ElideRight
                    }
                }
            }
        }

        RowLayout {
            id: body
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 0

            Rectangle {
                visible: root.width >= 1024
                Layout.preferredWidth: visible ? 224 : 0
                Layout.fillHeight: true
                color: palette.secondarySurface

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 16
                    spacing: 8

                    Text {
                        text: "XCPS"
                        color: palette.secondaryText
                        font.pixelSize: 11
                        font.bold: true
                        Layout.leftMargin: 8
                        Layout.bottomMargin: 8
                    }

                    Repeater {
                        model: root.pageItems
                        delegate: Button {
                            id: sidebarPageButton
                            Layout.fillWidth: true
                            Layout.preferredHeight: 44
                            text: modelData.icon + "   " + root.translate(modelData.key)
                            checkable: true
                            checked: root.currentPage === index
                            Accessible.name: root.translate(modelData.key)
                            onClicked: root.currentPage = index
                            background: Rectangle {
                                radius: 8
                                color: sidebarPageButton.checked ? root.colors.surface : "transparent"
                                border.color: sidebarPageButton.visualFocus ? root.colors.focus : "transparent"
                            }
                            contentItem: Text {
                                text: sidebarPageButton.text
                                color: sidebarPageButton.checked ? root.colors.primary : root.colors.secondaryText
                                font.pixelSize: 13
                                font.bold: sidebarPageButton.checked
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                verticalAlignment: Text.AlignVCenter
                                elide: Text.ElideRight
                            }
                        }
                    }

                    Item { Layout.fillHeight: true }

                    Text {
                        text: root.translate("version") + "  " + root.translate("versionNumber")
                        color: palette.secondaryText
                        font.pixelSize: 11
                        Layout.leftMargin: 8
                    }
                }
            }

            StackLayout {
                id: pageStack
                Layout.fillWidth: true
                Layout.fillHeight: true
                currentIndex: root.currentPage

                ScrollView {
                    id: overviewScroll
                    clip: true
                    ScrollBar.vertical.policy: ScrollBar.AsNeeded
                    ColumnLayout {
                        width: overviewScroll.availableWidth
                        spacing: 16
                        Item { Layout.preferredHeight: 8 }

                        ColumnLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            spacing: 4
                            Text {
                                text: root.translate("welcome")
                                color: palette.primaryText
                                font.pixelSize: root.phone ? 22 : 26
                                font.bold: true
                                Layout.fillWidth: true
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                wrapMode: Text.WordWrap
                            }
                            Text {
                                text: root.translate("overviewIntro")
                                color: palette.secondaryText
                                font.pixelSize: 14
                                Layout.fillWidth: true
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                wrapMode: Text.WordWrap
                            }
                        }

                        Rectangle {
                            visible: root.showingSamples
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: sampleBannerText.implicitHeight + 24
                            radius: 10
                            color: root.darkTheme ? "#3A2D17" : "#FFF7E6"
                            border.color: palette.warning
                            Text {
                                id: sampleBannerText
                                anchors.fill: parent
                                anchors.margins: 12
                                text: root.translate("sampleNote")
                                color: palette.warning
                                font.pixelSize: 13
                                wrapMode: Text.WordWrap
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                            }
                        }

                        GridLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            columns: root.width < 600 ? 1 : root.width < 1024 ? 2 : 4
                            columnSpacing: 12
                            rowSpacing: 12

                            Repeater {
                                model: root.metricCards
                                delegate: Rectangle {
                                    Layout.fillWidth: true
                                    Layout.preferredHeight: 112
                                    radius: 12
                                    color: palette.surface
                                    border.color: palette.border
                                    Accessible.name: modelData.label + ": " + modelData.value

                                    Rectangle {
                                        width: 4
                                        height: parent.height - 32
                                        y: 16
                                        x: root.rtl ? parent.width - width : 0
                                        radius: 2
                                        color: modelData.accent
                                    }
                                    ColumnLayout {
                                        anchors.fill: parent
                                        anchors.leftMargin: root.rtl ? 14 : 20
                                        anchors.rightMargin: root.rtl ? 20 : 14
                                        anchors.topMargin: 16
                                        anchors.bottomMargin: 16
                                        spacing: 8
                                        Text {
                                            text: modelData.label
                                            color: palette.secondaryText
                                            font.pixelSize: 12
                                            Layout.fillWidth: true
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                            wrapMode: Text.WordWrap
                                        }
                                        Text {
                                            text: modelData.value
                                            color: palette.primaryText
                                            font.pixelSize: root.phone ? 20 : 24
                                            font.bold: true
                                            Layout.fillWidth: true
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                            elide: Text.ElideRight
                                            LayoutMirroring.enabled: false
                                        }
                                    }
                                }
                            }
                        }

                        GridLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            columns: root.width < 760 ? 1 : 2
                            columnSpacing: 12
                            rowSpacing: 12

                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: 164
                                radius: 12
                                color: palette.surface
                                border.color: palette.border
                                ColumnLayout {
                                    anchors.fill: parent
                                    anchors.margins: 18
                                    spacing: 8
                                    Text {
                                        text: root.visibleLatestIsExplanation()
                                              ? root.translate("explanationEvent")
                                              : root.translate("latestAction")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: dashboardModel.hasEvents || root.showingSamples
                                              ? (root.visibleLatestIsExplanation()
                                                 ? root.visibleLatestTaxonomy()
                                                 : root.skillName(root.visibleLatestSkill()))
                                              : root.translate("noCompletedAction")
                                        color: palette.primaryText
                                        font.pixelSize: 18
                                        font.bold: true
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        visible: root.visibleLatestIsExplanation()
                                        text: root.translate("rule") + ": "
                                              + root.visibleLatestSkill() + "  ·  "
                                              + root.translate("eventId") + ": "
                                              + root.visibleLatestEventId()
                                        color: palette.secondaryText
                                        font.pixelSize: 11
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: dashboardModel.hasEvents || root.showingSamples
                                              ? root.translate("reportedAt") + "  " + root.visibleLatestTime()
                                              : root.translate("notReported")
                                        color: palette.secondaryText
                                        font.pixelSize: 12
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        LayoutMirroring.enabled: false
                                    }
                                }
                            }

                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: 146
                                radius: 12
                                color: palette.surface
                                border.color: palette.border
                                ColumnLayout {
                                    anchors.fill: parent
                                    anchors.margins: 18
                                    spacing: 8
                                    Text {
                                        text: root.visibleLatestIsExplanation()
                                              ? root.translate("explanationEvent")
                                              : root.translate("latestExplanation")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: dashboardModel.hasEvents || root.showingSamples
                                              ? root.visibleLatestMessage()
                                              : root.translate("noExplanation")
                                        color: palette.primaryText
                                        font.pixelSize: 14
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        maximumLineCount: 4
                                        elide: Text.ElideRight
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        LayoutMirroring.enabled: false
                                    }
                                    Text {
                                        text: root.visibleLatestIsExplanation()
                                              ? root.translate("facts")
                                              : root.translate("robotMessageOriginal")
                                        color: palette.secondaryText
                                        font.pixelSize: 11
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                }
                            }
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: currentActionColumn.implicitHeight + 32
                            radius: 12
                            color: palette.secondarySurface
                            border.color: palette.border
                            ColumnLayout {
                                id: currentActionColumn
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 6
                                Text {
                                    text: root.translate("currentAction")
                                    color: palette.primaryText
                                    font.pixelSize: 14
                                    font.bold: true
                                }
                                Text {
                                    id: currentActionText
                                    text: root.translate("notReported")
                                    color: palette.secondaryText
                                    font.pixelSize: 13
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("simulationTime") + ": "
                                          + root.translate("simulationTimeUnavailable")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }

                        Item { Layout.preferredHeight: 12 }
                    }
                }

                ScrollView {
                    id: explanationScroll
                    clip: true
                    ScrollBar.vertical.policy: ScrollBar.AsNeeded
                    ColumnLayout {
                        width: explanationScroll.availableWidth
                        spacing: 14
                        Item { Layout.preferredHeight: 8 }
                        ColumnLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            spacing: 4
                            Text {
                                text: root.translate("explanations")
                                color: palette.primaryText
                                font.pixelSize: 24
                                font.bold: true
                                Layout.fillWidth: true
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                            }
                            Text {
                                text: root.translate("untranslated")
                                color: palette.secondaryText
                                font.pixelSize: 13
                                Layout.fillWidth: true
                                wrapMode: Text.WordWrap
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                            }
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: explanationBody.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: explanationBody
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 8
                                Text {
                                    text: root.visibleLatestIsExplanation()
                                          ? root.translate("explanationEvent")
                                          : root.translate("whatHappened")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    font.bold: true
                                }
                                Text {
                                    text: dashboardModel.hasEvents || root.showingSamples
                                          ? (root.visibleLatestIsExplanation()
                                             ? root.visibleLatestTaxonomy()
                                             : root.skillName(root.visibleLatestSkill()))
                                          : root.translate("noSkillResult")
                                    color: palette.primaryText
                                    font.pixelSize: 17
                                    font.bold: true
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    visible: root.visibleLatestIsExplanation()
                                    text: root.translate("rule") + ": "
                                          + root.visibleLatestSkill() + "  ·  "
                                          + root.translate("eventId") + ": "
                                          + root.visibleLatestEventId()
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Rectangle {
                                    Layout.fillWidth: true
                                    height: 1
                                    color: palette.border
                                }
                                Text {
                                    text: root.visibleLatestIsExplanation()
                                          ? root.translate("facts")
                                          : root.translate("whyReported")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    font.bold: true
                                }
                                Text {
                                    text: dashboardModel.hasEvents || root.showingSamples
                                          ? root.visibleLatestMessage()
                                          : root.translate("noExplanation")
                                    color: palette.primaryText
                                    font.pixelSize: 14
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    LayoutMirroring.enabled: false
                                }
                                Text {
                                    text: root.translate("noCause")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }

                        GridLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            columns: root.width < 700 ? 1 : 2
                            columnSpacing: 12
                            rowSpacing: 12
                            Repeater {
                                model: [
                                    { title: root.translate("result"),
                                      body: dashboardModel.hasEvents || root.showingSamples
                                            ? (root.visibleLatestHasOutcome()
                                               ? (root.visibleLatestSuccess()
                                                  ? root.translate("success")
                                                  : root.translate("failure"))
                                               : root.translate("resultNotApplicable"))
                                            : root.translate("noSkillResult") },
                                    { title: root.translate("evidence"),
                                      body: root.translate("evidenceTopic") },
                                    { title: root.translate("nextStep"),
                                      body: root.translate("noRecommendation") },
                                    { title: root.translate("simulationTime"),
                                      body: root.visibleLatestIsExplanation()
                                            ? root.visibleLatestTime()
                                            : root.translate("simulationTimeUnavailable") }
                                ]
                                delegate: Rectangle {
                                    Layout.fillWidth: true
                                    Layout.preferredHeight: Math.max(100, explanationDetail.implicitHeight + 32)
                                    radius: 12
                                    color: palette.surface
                                    border.color: palette.border
                                    ColumnLayout {
                                        id: explanationDetail
                                        anchors.fill: parent
                                        anchors.margins: 16
                                        spacing: 8
                                        Text {
                                            text: modelData.title
                                            color: palette.secondaryText
                                            font.pixelSize: 12
                                            font.bold: true
                                            Layout.fillWidth: true
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        }
                                        Text {
                                            text: modelData.body
                                            color: palette.primaryText
                                            font.pixelSize: 13
                                            Layout.fillWidth: true
                                            wrapMode: Text.WordWrap
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        }
                                    }
                                }
                            }
                        }
                        Item { Layout.preferredHeight: 12 }
                    }
                }

                ScrollView {
                    id: historyScroll
                    clip: true
                    ScrollBar.vertical.policy: ScrollBar.AsNeeded
                    ColumnLayout {
                        width: historyScroll.availableWidth
                        spacing: 14
                        Item { Layout.preferredHeight: 8 }
                        RowLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            Text {
                                text: root.translate("history")
                                color: palette.primaryText
                                font.pixelSize: 24
                                font.bold: true
                                Layout.fillWidth: true
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                            }
                            Button {
                                text: root.translate("clearHistory")
                                enabled: dashboardModel.eventCount > 0
                                Accessible.name: root.translate("clearHistory")
                                onClicked: clearDialog.open()
                            }
                        }

                        Rectangle {
                            visible: root.showingSamples
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: historySampleText.implicitHeight + 24
                            radius: 10
                            color: root.darkTheme ? "#3A2D17" : "#FFF7E6"
                            border.color: palette.warning
                            Text {
                                id: historySampleText
                                anchors.fill: parent
                                anchors.margins: 12
                                text: root.translate("sampleNote")
                                color: palette.warning
                                font.pixelSize: 13
                                wrapMode: Text.WordWrap
                                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                            }
                        }

                        RowLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            spacing: 10
                            TextField {
                                id: searchField
                                Layout.fillWidth: true
                                placeholderText: root.translate("searchPlaceholder")
                                text: dashboardModel.searchQuery
                                Accessible.name: root.translate("searchPlaceholder")
                                onTextEdited: dashboardModel.searchQuery = text
                                background: Rectangle {
                                    radius: 8
                                    color: palette.surface
                                    border.color: searchField.activeFocus ? palette.focus : palette.border
                                    border.width: searchField.activeFocus ? 2 : 1
                                }
                            }
                            ComboBox {
                                id: filterCombo
                                Layout.preferredWidth: root.phone ? 118 : 156
                                model: [
                                    root.translate("allEvents"),
                                    root.translate("successfulOnly"),
                                    root.translate("failedOnly"),
                                    root.translate("explanationsOnly")
                                ]
                                currentIndex: dashboardModel.filter === "success" ? 1
                                              : dashboardModel.filter === "failure" ? 2
                                              : dashboardModel.filter === "explanation" ? 3 : 0
                                Accessible.name: root.translate("filter")
                                onActivated: dashboardModel.filter =
                                                 ["all", "success", "failure", "explanation"][index]
                            }
                        }

                        ListView {
                            id: eventList
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            Layout.preferredHeight: Math.max(260, contentHeight)
                            spacing: 10
                            clip: true
                            interactive: false
                            model: root.showingSamples ? sampleEvents : dashboardModel
                            delegate: Rectangle {
                                id: eventCard
                                property bool isPreviewSample: sample
                                property bool sampleMatches: !sample || root.sampleMatchesCurrentFilter(
                                    success, skill, params, message, eventKind, taxonomyLeaf, eventId)
                                visible: !sample || sampleMatches
                                width: eventList.width
                                height: visible ? eventContent.implicitHeight + 30 : 0
                                radius: 12
                                color: palette.surface
                                border.color: palette.border
                                Accessible.name: root.skillName(skill) + ", "
                                                 + (hasOutcome
                                                    ? (success ? root.translate("success")
                                                               : root.translate("failure"))
                                                    : root.translate("explanationEvent"))

                                Rectangle {
                                    width: 4
                                    height: parent.height - 24
                                    y: 12
                                    x: root.rtl ? parent.width - width : 0
                                    radius: 2
                                    color: !hasOutcome ? palette.primary
                                          : success ? palette.success : palette.error
                                }

                                ColumnLayout {
                                    id: eventContent
                                    anchors.fill: parent
                                    anchors.leftMargin: root.rtl ? 14 : 20
                                    anchors.rightMargin: root.rtl ? 20 : 14
                                    anchors.topMargin: 14
                                    anchors.bottomMargin: 14
                                    spacing: 8

                                    RowLayout {
                                        Layout.fillWidth: true
                                        spacing: 8
                                        Text {
                                            text: eventKind === "explanation"
                                                  ? (taxonomyLeaf || skill) : root.skillName(skill)
                                            color: palette.primaryText
                                            font.pixelSize: 15
                                            font.bold: true
                                            Layout.fillWidth: true
                                            wrapMode: Text.WordWrap
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        }
                                        Text {
                                            text: !hasOutcome
                                                  ? root.translate("explanationEvent")
                                                  : success ? "✓  " + root.translate("success")
                                                            : "!  " + root.translate("failure")
                                            color: !hasOutcome ? palette.primary
                                                  : success ? palette.success : palette.error
                                            font.pixelSize: 11
                                            font.bold: true
                                            horizontalAlignment: Text.AlignRight
                                        }
                                        Text {
                                            text: eventTime
                                                  ? (simulationTime
                                                     ? root.translate("simulationTimeShort") + " "
                                                       + eventTime + " s"
                                                     : eventTime)
                                                  : ""
                                            color: palette.secondaryText
                                            font.pixelSize: 11
                                            Layout.preferredWidth: 72
                                            horizontalAlignment: Text.AlignRight
                                            LayoutMirroring.enabled: false
                                        }
                                    }

                                    Text {
                                        text: isPreviewSample ? root.translate("sampleRecord")
                                              : eventKind === "explanation"
                                                ? root.translate("explanationEvent")
                                                : root.translate("completed")
                                        color: palette.secondaryText
                                        font.pixelSize: 11
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }

                                    Text {
                                        visible: eventKind === "explanation"
                                        text: root.translate("rule") + ": " + skill
                                              + "  ·  " + root.translate("eventId") + ": " + eventId
                                        color: palette.secondaryText
                                        font.pixelSize: 11
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }

                                    Text {
                                        text: message
                                        color: palette.primaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                        LayoutMirroring.enabled: false
                                    }

                                    Button {
                                        id: detailsButton
                                        text: eventCard.isPreviewSample
                                              ? (detailsColumn.visible ? root.translate("hideDetails")
                                                                       : root.translate("showDetails"))
                                              : (detailsColumn.visible ? root.translate("hideDetails")
                                                                       : root.translate("showDetails"))
                                        Accessible.name: root.translate("technicalDetails")
                                        onClicked: detailsColumn.visible = !detailsColumn.visible
                                        contentItem: Text {
                                            text: detailsButton.text
                                            color: palette.primary
                                            font.pixelSize: 12
                                            font.bold: true
                                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                            verticalAlignment: Text.AlignVCenter
                                        }
                                        background: Rectangle {
                                            color: detailsButton.visualFocus ? palette.secondarySurface : "transparent"
                                            radius: 6
                                            border.color: detailsButton.visualFocus ? palette.focus : "transparent"
                                        }
                                        Layout.alignment: root.rtl ? Qt.AlignRight : Qt.AlignLeft
                                    }

                                    ColumnLayout {
                                        id: detailsColumn
                                        visible: false
                                        Layout.fillWidth: true
                                        spacing: 6
                                        Text {
                                            text: root.translate(eventKind === "explanation"
                                                                 ? "rule" : "originalSkillId")
                                                  + ": " + skill
                                            color: palette.secondaryText
                                            font.family: "monospace"
                                            font.pixelSize: 11
                                            Layout.fillWidth: true
                                            wrapMode: Text.WrapAnywhere
                                            LayoutMirroring.enabled: false
                                        }
                                        Text {
                                            text: root.translate(eventKind === "explanation"
                                                                 ? "facts" : "parameters")
                                                  + ": " + params
                                            color: palette.secondaryText
                                            font.family: "monospace"
                                            font.pixelSize: 11
                                            Layout.fillWidth: true
                                            wrapMode: Text.WrapAnywhere
                                            LayoutMirroring.enabled: false
                                        }
                                    }
                                }
                            }
                        }

                        Text {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            Layout.preferredHeight: 80
                            visible: eventList.count === 0
                                     || (root.showingSamples && eventList.count > 0
                                         && eventList.contentHeight === 0)
                            text: dashboardModel.eventCount === 0 && !root.showingSamples
                                  ? root.translate("noEvents") : root.translate("noMatches")
                            color: palette.secondaryText
                            font.pixelSize: 14
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                            wrapMode: Text.WordWrap
                        }
                        Item { Layout.preferredHeight: 12 }
                    }
                }

                ScrollView {
                    id: projectSummaryScroll
                    clip: true
                    ScrollBar.vertical.policy: ScrollBar.AsNeeded
                    ColumnLayout {
                        width: projectSummaryScroll.availableWidth
                        spacing: 14
                        Item { Layout.preferredHeight: 8 }
                        Text {
                            text: root.translate("projectSummary")
                            color: palette.primaryText
                            font.pixelSize: 24
                            font.bold: true
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: projectOverview.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: projectOverview
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 8
                                Text {
                                    text: root.translate("projectTitle")
                                    color: palette.primaryText
                                    font.pixelSize: 18
                                    font.bold: true
                                    Layout.fillWidth: true
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("projectDescription")
                                    color: palette.secondaryText
                                    font.pixelSize: 14
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }

                        GridLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            columns: root.width < 760 ? 1 : 2
                            columnSpacing: 12
                            rowSpacing: 12

                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: projectPurposeBody.implicitHeight + 32
                                radius: 12
                                color: palette.surface
                                border.color: palette.border
                                ColumnLayout {
                                    id: projectPurposeBody
                                    anchors.fill: parent
                                    anchors.margins: 16
                                    spacing: 8
                                    Text {
                                        text: root.translate("projectPurpose")
                                        color: palette.primaryText
                                        font.pixelSize: 15
                                        font.bold: true
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: root.translate("projectPurposeText")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                }
                            }

                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: scenarioBody.implicitHeight + 32
                                radius: 12
                                color: palette.surface
                                border.color: palette.border
                                ColumnLayout {
                                    id: scenarioBody
                                    anchors.fill: parent
                                    anchors.margins: 16
                                    spacing: 8
                                    Text {
                                        text: root.translate("scenarios")
                                        color: palette.primaryText
                                        font.pixelSize: 15
                                        font.bold: true
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: root.translate("setScenario")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: root.translate("cleanScenario")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Text {
                                        text: root.translate("twoPersonScenario")
                                        color: palette.secondaryText
                                        font.pixelSize: 13
                                        Layout.fillWidth: true
                                        wrapMode: Text.WordWrap
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                }
                            }
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: readmeActions.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: readmeActions
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 8
                                Button {
                                    text: root.translate("copyReadme")
                                    Accessible.name: root.translate("copyReadme")
                                    enabled: dashboardModel.readmeAvailable
                                    highlighted: true
                                    onClicked: {
                                        root.readmeCopyFeedback = dashboardModel.copyReadmeToClipboard()
                                                ? "readmeCopied" : "readmeCopyFailed"
                                        readmeCopyFeedbackTimer.restart()
                                    }
                                }
                                Text {
                                    visible: true
                                    text: !dashboardModel.readmeAvailable
                                          ? root.translate("readmeUnavailable")
                                          : root.readmeCopyFeedback === ""
                                            ? root.translate("copyReadmeHint")
                                            : root.translate(root.readmeCopyFeedback)
                                    color: root.readmeCopyFeedback === "readmeCopyFailed"
                                           ? palette.error
                                           : root.readmeCopyFeedback === "readmeCopied"
                                             ? palette.success : palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }
                        Item { Layout.preferredHeight: 12 }
                    }
                }

                ScrollView {
                    id: settingsScroll
                    clip: true
                    ScrollBar.vertical.policy: ScrollBar.AsNeeded
                    ColumnLayout {
                        width: settingsScroll.availableWidth
                        spacing: 14
                        Item { Layout.preferredHeight: 8 }
                        Text {
                            text: root.translate("settings")
                            color: palette.primaryText
                            font.pixelSize: 24
                            font.bold: true
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: preferences.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: preferences
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 12

                                RowLayout {
                                    Layout.fillWidth: true
                                    Text {
                                        text: root.translate("theme")
                                        color: palette.primaryText
                                        font.pixelSize: 14
                                        font.bold: true
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    Button {
                                        text: root.translate("light")
                                        checkable: true
                                        checked: dashboardModel.theme === "light"
                                        Accessible.name: root.translate("light")
                                        onClicked: dashboardModel.theme = "light"
                                    }
                                    Button {
                                        text: root.translate("dark")
                                        checkable: true
                                        checked: dashboardModel.theme === "dark"
                                        Accessible.name: root.translate("dark")
                                        onClicked: dashboardModel.theme = "dark"
                                    }
                                }

                                Rectangle {
                                    Layout.fillWidth: true
                                    height: 1
                                    color: palette.border
                                }

                                RowLayout {
                                    Layout.fillWidth: true
                                    Text {
                                        text: root.translate("language")
                                        color: palette.primaryText
                                        font.pixelSize: 14
                                        font.bold: true
                                        Layout.fillWidth: true
                                        horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                    }
                                    ComboBox {
                                        id: settingsLanguage
                                        Layout.preferredWidth: root.phone ? 130 : 180
                                        model: root.languages
                                        currentIndex: root.languageIndex()
                                        Accessible.name: root.translate("language")
                                        onActivated: root.setLanguageFromIndex(index)
                                    }
                                }
                                Text {
                                    text: root.translate("untranslated")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }

                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: aboutBody.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: aboutBody
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 8
                                Text {
                                    text: root.translate("about")
                                    color: palette.primaryText
                                    font.pixelSize: 15
                                    font.bold: true
                                }
                                Text {
                                    text: root.translate("version") + ": " + root.translate("versionNumber")
                                    color: palette.secondaryText
                                    font.pixelSize: 13
                                }
                                Text {
                                    text: root.translate("interfaceInfo")
                                    color: palette.secondaryText
                                    font.pixelSize: 13
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate(dashboardModel.connected
                                                         ? "connectionWaiting"
                                                         : "connectionUnavailable")
                                    color: dashboardModel.connected
                                           ? palette.secondaryText : palette.warning
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }
                        Rectangle {
                            Layout.fillWidth: true
                            Layout.leftMargin: 24
                            Layout.rightMargin: 24
                            implicitHeight: privacyBody.implicitHeight + 32
                            radius: 12
                            color: palette.surface
                            border.color: palette.border
                            ColumnLayout {
                                id: privacyBody
                                anchors.fill: parent
                                anchors.margins: 16
                                spacing: 8
                                Text {
                                    text: root.translate("dataPrivacy")
                                    color: palette.primaryText
                                    font.pixelSize: 15
                                    font.bold: true
                                    Layout.fillWidth: true
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("eventDataPrivacy")
                                    color: palette.primaryText
                                    font.pixelSize: 13
                                    font.bold: true
                                    Layout.fillWidth: true
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("eventDataPrivacyText")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Rectangle {
                                    Layout.fillWidth: true
                                    height: 1
                                    color: palette.border
                                }
                                Text {
                                    text: root.translate("localPreferencesPrivacy")
                                    color: palette.primaryText
                                    font.pixelSize: 13
                                    font.bold: true
                                    Layout.fillWidth: true
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("localPreferencesPrivacyText")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Rectangle {
                                    Layout.fillWidth: true
                                    height: 1
                                    color: palette.border
                                }
                                Text {
                                    text: root.translate("networkPrivacy")
                                    color: palette.primaryText
                                    font.pixelSize: 13
                                    font.bold: true
                                    Layout.fillWidth: true
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("networkPrivacyText")
                                    color: palette.secondaryText
                                    font.pixelSize: 12
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                                Text {
                                    text: root.translate("privacyDisclaimer")
                                    color: palette.warning
                                    font.pixelSize: 11
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
                                }
                            }
                        }
                        Item { Layout.preferredHeight: 12 }
                    }
                }
            }
        }

        ComboBox {
            id: phoneNavigation
            visible: root.phone
            Layout.fillWidth: true
            Layout.preferredHeight: 48
            Layout.leftMargin: 12
            Layout.rightMargin: 12
            model: root.pageItems.map(function(item) { return root.translate(item.key) })
            currentIndex: root.currentPage
            Accessible.name: root.translate("navigateToPage")
            onActivated: root.currentPage = index
        }
    }

    Dialog {
        id: clearDialog
        modal: true
        title: root.translate("confirmClearTitle")
        width: Math.min(root.width - 32, 400)
        x: (root.width - width) / 2
        y: (root.height - height) / 2
        background: Rectangle {
            color: palette.surface
            border.color: palette.border
            radius: 12
        }
        contentItem: ColumnLayout {
            spacing: 14
            Text {
                text: root.translate("confirmClearText")
                color: palette.primaryText
                font.pixelSize: 14
                Layout.fillWidth: true
                wrapMode: Text.WordWrap
                horizontalAlignment: root.rtl ? Text.AlignRight : Text.AlignLeft
            }
            RowLayout {
                Layout.fillWidth: true
                Item { Layout.fillWidth: true }
                Button {
                    text: root.translate("cancel")
                    onClicked: clearDialog.close()
                }
                Button {
                    text: root.translate("clear")
                    highlighted: true
                    onClicked: {
                        dashboardModel.clearEvents()
                        clearDialog.close()
                    }
                }
            }
        }
    }

    property int currentPage: 0
}
