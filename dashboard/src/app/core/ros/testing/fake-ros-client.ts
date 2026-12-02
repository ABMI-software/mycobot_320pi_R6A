import { signal } from '@angular/core';
import { Observable, Subject, filter, map } from 'rxjs';
import { ConnectionStatus, RosClient, RosNotConnectedError, RosServiceError } from '../ros-client';

export interface PublishedMessage {
  topic: string;
  messageType: string;
  message: unknown;
}

/** Un appel de service fait par l'application, en attente de la réponse que le test choisira. */
export interface ServiceCall {
  service: string;
  serviceType: string;
  request: unknown;
  /** Simule la réponse du service. */
  respond(response: unknown): void;
  /** Simule un échec de l'appel côté rosbridge. */
  fail(reason: string): void;
}

/**
 * Faux RosClient pour les tests, sans robot ni rosbridge.
 * - `published` : tout ce que l'application a publié ;
 * - `emit()` : simule un message arrivant de ROS ;
 * - `serviceCalls` : appels de service en attente, à résoudre avec respond() ou fail() ;
 * - `status.set('disconnected')` : simule une coupure.
 *
 * Utilisation : providers: [{ provide: RosClient, useValue: new FakeRosClient() }]
 */
export class FakeRosClient extends RosClient {
  readonly url = 'ws://fake-rosbridge:9090';
  readonly status = signal<ConnectionStatus>('connected');
  readonly published: PublishedMessage[] = [];
  readonly serviceCalls: ServiceCall[] = [];
  private readonly incoming = new Subject<{ topic: string; message: unknown }>();

  publish<T>(topic: string, messageType: string, message: T): void {
    if (this.status() !== 'connected') {
      throw new RosNotConnectedError();
    }
    this.published.push({ topic, messageType, message });
  }

  subscribe<T>(topic: string): Observable<T> {
    return this.incoming.pipe(
      filter((incoming) => incoming.topic === topic),
      map((incoming) => incoming.message as T),
    );
  }

  callService<Req, Res>(service: string, serviceType: string, request: Req): Observable<Res> {
    return new Observable<Res>((subscriber) => {
      if (this.status() !== 'connected') {
        subscriber.error(new RosNotConnectedError());
        return;
      }
      this.serviceCalls.push({
        service,
        serviceType,
        request,
        respond: (response) => {
          subscriber.next(response as Res);
          subscriber.complete();
        },
        fail: (reason) => subscriber.error(new RosServiceError(service, reason)),
      });
    });
  }

  emit(topic: string, message: unknown): void {
    this.incoming.next({ topic, message });
  }
}
