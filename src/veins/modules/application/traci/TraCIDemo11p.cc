//
// Copyright (C) 2006-2011 Christoph Sommer <christoph.sommer@uibk.ac.at>
//
// Documentation for these modules is at http://veins.car2x.org/
//
// SPDX-License-Identifier: GPL-2.0-or-later
//
// This program is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
//

#include "veins/modules/application/traci/TraCIDemo11p.h"

#include "veins/modules/application/traci/TraCIDemo11pMessage_m.h"


using namespace veins;

Define_Module(veins::TraCIDemo11p);

void TraCIDemo11p::initialize(int stage)
{
    DemoBaseApplLayer::initialize(stage);
    if (stage == 0) {
        sentMessage = false;
        lastDroveAt = simTime();
        currentSubscribedServiceId = -1;
        
        intersectionCenter = Coord(500, 500); // on les trouve dans .net.xml OU sur sumo avec notre curseur
        isInCriticalZone = false;
        timeEnteredZone = 0;
        sendCAMTimer = new cMessage("camTimer"); 
        clusterDecisionTimer = new cMessage("clusterDecision");
        resumeDrivingTimer = new cMessage("resumeDriving");
    }
}

void TraCIDemo11p::onWSA(DemoServiceAdvertisment* wsa)
{
    if (currentSubscribedServiceId == -1) {
        mac->changeServiceChannel(static_cast<Channel>(wsa->getTargetChannel()));
        currentSubscribedServiceId = wsa->getPsid();
        if (currentOfferedServiceId != wsa->getPsid()) {
            stopService();
            startService(static_cast<Channel>(wsa->getTargetChannel()), wsa->getPsid(), "Mirrored Traffic Service");
        }
    }
}

void TraCIDemo11p::onWSM(BaseFrame1609_4* frame)
{
    TraCIDemo11pMessage* wsm = check_and_cast<TraCIDemo11pMessage*>(frame);
    
    // vérif qu'on se parle pas à nous-même
    if (wsm->getSenderVehicleId() == myId || wsm->getSenderAddress() == myId) {
        return; 
    }
    
    int type = wsm->getMessageType();
    
    //1 = CAM
    if (type == 1) {
        long senderId = wsm->getSenderVehicleId();
        
        knownVehicles[senderId].entryEdge = wsm->getEntryEdge();
        knownVehicles[senderId].timeEnteredZone = wsm->getTimeEnteredZone();
        knownVehicles[senderId].position = wsm->getCurrentPos();
        knownVehicles[senderId].lastSeen = simTime(); 
        
        // EV << "[Véhicule " << myId << "] A enregistré les infos de la voiture " << senderId << endl;
    } 
    // 2 = ordre (provient du CH)
    else if (type == 2) {
        std::string allowedEdge = wsm->getEntryEdge(); //voie autorisée par le CH
        std::string myCurrentEdge = traciVehicle->getRoadId();
        double myDist = curPosition.distance(intersectionCenter);
        bool isLeavingIntersection = (myCurrentEdge.find("TL2") == 0); //si ma voie commence par TL2 ça veut dire que j'ai déjà passé l'intersection

        if (myCurrentEdge == allowedEdge) { // on est sur la voie autorisée
            EV << "[Véhicule " << myId << "] Le CH me donne le feu vert, j'avance !" << endl;
            traciVehicle->setSpeed(-1); // -1 = on roule normal comme écrit dans les fichiers de config
            //juste pour mieux visualiser : on change les couleurs dans sumo ET omnet
            traciVehicle->setColor(TraCIColor(0, 255, 0, 255)); 
            findHost()->getDisplayString().setTagArg("i", 1, "green");
        } 
        else if (isLeavingIntersection) { // on ignore
            EV << "[Véhicule " << myId << "] J'ai déjà passé l'intersection donc j'ignore l'ordre." << endl;
            traciVehicle->setSpeed(-1);
            traciVehicle->setColor(TraCIColor(0, 255, 0, 255));
            findHost()->getDisplayString().setTagArg("i", 1, "green");
        }
        else if (myCurrentEdge[0] == ':' || myDist <= 15.0) { //soit je suis déjà dans l'intersection (:) soit je suis très proche
            EV << "[Véhicule " << myId << "] Déjà engagé dans l'intersection donc je continue." << endl;
            traciVehicle->setSpeed(-1);
            traciVehicle->setColor(TraCIColor(0, 255, 0, 255));
            findHost()->getDisplayString().setTagArg("i", 1, "green");
        }
        else if (myDist > 80.0) { // pas dans la zone de danger
            EV << "[Véhicule " << myId << "] Pas prioritaire, mais loin (" << myDist << "m). Je continue de rouler." << endl;
            traciVehicle->setSpeed(-1);
            traciVehicle->setColor(TraCIColor(0, 255, 0, 255));
            findHost()->getDisplayString().setTagArg("i", 1, "green");
        }
        else { // dans la zone de danger
            EV << "[Véhicule " << myId << "] En zone de danger (" << myDist << "m). Je m'arrête." << endl;
            traciVehicle->setSpeed(0); 
            traciVehicle->setColor(TraCIColor(255, 0, 0, 255));
            findHost()->getDisplayString().setTagArg("i", 1, "red");
            
            if (resumeDrivingTimer->isScheduled()) cancelEvent(resumeDrivingTimer); 
            scheduleAt(simTime() + 3.0, resumeDrivingTimer); // on prépare le redémarrage dans 3 secondes si jamais il y a un soucis avec le CH
        }
    }
}

void TraCIDemo11p::handleSelfMsg(cMessage* msg)
{
    if (msg == sendCAMTimer) {
        sendCAM();
        scheduleAt(simTime() + 1.0 + uniform(0.01, 0.1), sendCAMTimer); // uniform pour éviter les collisions
        return; 
    }
    
    if (msg == clusterDecisionTimer) {
        makeClusterDecision();
        return; 
    }
    
    if (msg == resumeDrivingTimer) { // si jamais il y a eu un soucis avec le CH
        EV << "[Véhicule " << myId << "] Aucun ordre de stop récent du CH. Je redémarre." << endl;
        traciVehicle->setSpeed(-1);
        traciVehicle->setColor(TraCIColor(0, 255, 0, 255));
        findHost()->getDisplayString().setTagArg("i", 1, "green");
        return; 
    }

    if (TraCIDemo11pMessage* wsm = dynamic_cast<TraCIDemo11pMessage*>(msg)) {
        // send this message on the service channel until the counter is 3 or higher.
        // this code only runs when channel switching is enabled
        sendDown(wsm->dup());
        wsm->setSerial(wsm->getSerial() + 1);
        if (wsm->getSerial() >= 3) {
            // stop service advertisements
            stopService();
            delete (wsm);
        }
        else {
            scheduleAt(simTime() + 1, wsm);
        }
    }
    else {
        DemoBaseApplLayer::handleSelfMsg(msg);
    }
}

void TraCIDemo11p::handlePositionUpdate(cObject* obj) {
    DemoBaseApplLayer::handlePositionUpdate(obj);
    
    Coord myPos = curPosition;
    double distanceToCenter = myPos.distance(intersectionCenter);
    if (distanceToCenter <= 400.0) {
        if (!isInCriticalZone) { // j'entre dans la zone cluster pour la 1ere fois
            isInCriticalZone = true;
            timeEnteredZone = simTime();
            EV << "Véhicule " << myId << " entre dans la zone cluster, on démarre les CAMs." << endl;
            
            scheduleAt(simTime() + uniform(0.01, 0.1), sendCAMTimer);
            scheduleAt(simTime() + uniform(2.0, 3.0), clusterDecisionTimer); // Timer d'élection
            
        }
        
        simtime_t timeSpentInZone = simTime() - timeEnteredZone;
        std::string currentEdge = traciVehicle->getRoadId(); // route (ex : N2TL)
        std::string currentLane = traciVehicle->getLaneId(); // voie (ex : _0 = la plus à droite)
        
        EV << "--- INFO VÉHICULE " << myId << " ---" << endl;
        EV << "Temps dans la zone : " << timeSpentInZone << " s" << endl;
        EV << "Distance de l'intersection : " << distanceToCenter << " m" << endl;
        EV << "Edge actuel : " << currentEdge << " | Lane : " << currentLane << endl;
        
        std::list<std::string> plannedRoute = traciVehicle->getPlannedRoadIds(); // route dest.
        if (!plannedRoute.empty() && plannedRoute.size() > 1) {
            std::string nextEdge = *std::next(plannedRoute.begin()); 
            std::string direction = "Inconnue";

            if (currentEdge == "N2TL") {
                if (nextEdge == "TL2S") direction = "Tout droit";
                else if (nextEdge == "TL2E") direction = "Gauche";
                else if (nextEdge == "TL2W") direction = "Droite";
            }
            else if (currentEdge == "S2TL") {
                if (nextEdge == "TL2N") direction = "Tout droit";
                else if (nextEdge == "TL2W") direction = "Gauche";
                else if (nextEdge == "TL2E") direction = "Droite";
            }
            else if (currentEdge == "E2TL") {
                if (nextEdge == "TL2W") direction = "Tout droit";
                else if (nextEdge == "TL2S") direction = "Gauche";
                else if (nextEdge == "TL2N") direction = "Droite";
            }
            else if (currentEdge == "W2TL") {
                if (nextEdge == "TL2E") direction = "Tout droit";
                else if (nextEdge == "TL2N") direction = "Gauche";
                else if (nextEdge == "TL2S") direction = "Droite";
            }

            if (nextEdge[0] == ':') {
                 direction = "En cours de traversement";
            }

            EV << "Prochain edge prévu : " << nextEdge << endl;
            EV << "Destination déduite : " << direction << endl;
        }
        
    } 

    else { // on sort de la zone cluster
        if (isInCriticalZone) { 
            isInCriticalZone = false;
            EV << "Véhicule " << myId << " a quitté la zone cluster, arrêt des CAMs." << endl;
            
            //on annule les timers s'ils tournaient encore
            if (sendCAMTimer->isScheduled()) cancelEvent(sendCAMTimer); 
            if (clusterDecisionTimer->isScheduled()) cancelEvent(clusterDecisionTimer);
            if (resumeDrivingTimer->isScheduled()) cancelEvent(resumeDrivingTimer);
            
            traciVehicle->setColor(TraCIColor(0, 255, 0, 255));
            findHost()->getDisplayString().setTagArg("i", 1, "green");
        }
    }
}


void TraCIDemo11p::sendCAM() {
    TraCIDemo11pMessage* cam = new TraCIDemo11pMessage();
    populateWSM(cam); // remplit infos réseau
    
    cam->setMessageType(1); // message d'info (CAM)
    cam->setSenderVehicleId(myId);
    cam->setCurrentPos(curPosition);
    cam->setEntryEdge(traciVehicle->getRoadId().c_str());
    
    cam->setTimeEnteredZone(timeEnteredZone);
    EV << "Véhicule " << myId << " broadcast son CAM (Temps dans zone: " << simTime() - timeEnteredZone << "s)" << endl;
    sendDown(cam);
}

bool TraCIDemo11p::amIClusterHead() {
    for (auto const& [id, data] : knownVehicles) { // const car on ne fait que de la consultation, id et data représente l'id du véhicule et les données associées
        if (simTime() - data.lastSeen < 2.0) { // on ignore les voitures qui sont sorties de la zone depuis plus de 2secs pour éviter d'être inondé
            if (data.timeEnteredZone < timeEnteredZone) { //parmi toutes les voitures, si UNE est entrée avant moi alors je ne suis pas le CH
                return false; 
            }
            else if (data.timeEnteredZone == timeEnteredZone && id < myId) { // si on est rentrés au même moment, je prend le plus petit id
                return false;
            }
        }
    }
    return true; //c'est moi le CH (le plus ancien)
}

void TraCIDemo11p::makeClusterDecision() {
    if (!amIClusterHead()) { // je fais rien si je suis pas le CH
        EV << "[Véhicule " << myId << "] Je ne suis pas le CH, j'attends." << endl;
        scheduleAt(simTime() + 1.0, clusterDecisionTimer);
        return;
    }

    EV << "[Véhicule " << myId << "] --- Je suis le CH, je réfléchis sur ma décision... ---" << endl;
    
    traciVehicle->setColor(TraCIColor(255, 255, 0, 255)); 
    findHost()->getDisplayString().setTagArg("i", 1, "yellow");

    std::map<std::string, int> edgeCounts; //combien de voitures sur chaque route
    std::map<std::string, double> edgeMinDistances; // quel est la voiture la plus proche de l'intersection
    
    std::string myEdge = traciVehicle->getRoadId();
    
    if (myEdge.find("TL2") != 0 && myEdge[0] != ':') { // si c'est une voie d'entrée (que la voiture n'a pas déjà passé l'intersection OU est entrain)
        edgeCounts[myEdge] = 1; // on se compte nous-même
        edgeMinDistances[myEdge] = curPosition.distance(intersectionCenter); // la distance minimum est forcément nous-même au départ
    }

//on compte les autres dans l'ensemble des véhicules de la zone cluster
    for (auto const& [id, data] : knownVehicles) { 
        if (simTime() - data.lastSeen < 2.0) { // on ignore les véhicules sorti de la zone cluster
            std::string edge = data.entryEdge; // on prend la voie des véhicules présent dans la zone
            if (edge.find("TL2") != 0 && edge[0] != ':') { // on la compte seulement si c'est une voie d'entrée
                edgeCounts[edge]++;
                
                double dist = data.position.distance(intersectionCenter);
                // on vérifie si la voie est dans le dictionnaire OU si la distance min a changé on remplace la valeur
                if (edgeMinDistances.find(edge) == edgeMinDistances.end() || dist < edgeMinDistances[edge]) {
                    edgeMinDistances[edge] = dist;
                }
            }
        }
    }

    std::string bestEdge = myEdge; 
    int maxCount = 0;
// on compte le nombre de véhicules par voie
    for (auto const& [edge, count] : edgeCounts) {
        EV << "[CH] Analyse -> Voie " << edge << " : " << count << " voiture(s) (Plus proche à " << edgeMinDistances[edge] << "m)." << endl;
        if (count > maxCount) {
            maxCount = count;
            bestEdge = edge;
        } 
        else if (count == maxCount) { // si le nb de voitures est le même alors on fait le choix grâce à la voiture la plus proche
            if (edgeMinDistances[edge] < edgeMinDistances[bestEdge]) {
                bestEdge = edge;
                EV << "   -> Égalité : " << edge << " prend l'avantage car il est le plus proche." << endl;
            }
        }
    }
    if (maxCount == 0) { // cas où on trouve personne
        bestEdge = myEdge;
    }

    TraCIDemo11pMessage* decisionMsg = new TraCIDemo11pMessage();
    populateWSM(decisionMsg);
    
    decisionMsg->setMessageType(2); // Type 2 = ORDRE
    decisionMsg->setSenderVehicleId(myId);
    decisionMsg->setEntryEdge(bestEdge.c_str()); 
    
    EV << "[Véhicule " << myId << "] DECISION FINALE : La voie " << bestEdge << " a le feu vert" << endl;
    
    sendDown(decisionMsg);
    scheduleAt(simTime() + 2.0, clusterDecisionTimer); // on fait un choix toutes les 2 secondes
}
